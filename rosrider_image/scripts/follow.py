#!/usr/bin/env python3
"""
follow.py - turn in place to keep a card (AprilTag) straight ahead. No driving.

Looks for the target tag(s) in /tf (published by apriltag_ros, like the floor tags),
works out its bearing in base_link, and turns towards it. The bearing is measured at
the image time; the robot keeps turning while the image is processed, so the bearing
is turned into an absolute heading with the raw /odom yaw at that time, and the turn
is then controlled on /odom (32 Hz) towards that heading. No overshoot from the
camera delay, smooth between frames.

Same program interface as racetrack.py:
  commands (std_msgs/String on /card/command):
    start                 IDLE -> FOLLOW
    stop                  slow the turn down to zero, then IDLE
    estop                 zero at once, then IDLE
    speed_slow / speed_normal / speed_fast
                          max turn rate (speed_names / speed_w_max), any time
  state (latched) on /program/state, e.g. "follow FOLLOW speed=normal target=0 seen"
  publishes on /cmd_vel_stack (twist_mux, joystick has priority).
  Boots straight into FOLLOW (start_enabled, default true): turns as soon as it sees the card.
  stop / estop -> IDLE until the next start.
  In IDLE nothing is published (after a few zeros), so the joystick can drive.
  Target lost for lost_sec: stop turning and wait (no search).

Only run one program at a time: racetrack reacts to the same start/stop words.

  python3 follow.py --ros-args -p target_ids:="[0]"
  ros2 topic pub --once /card/command std_msgs/msg/String "{data: start}"
"""
import bisect
import math
import signal
import time

import numpy as np
import rclpy
import rclpy.time
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from scipy.spatial.transform import Rotation
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from tf2_ros import (Buffer, ConnectivityException, ExtrapolationException,
                     LookupException, TransformListener)

D = math.degrees
R = math.radians


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def clamp(v, lo, hi):
    return max(min(v, hi), lo)


def stamp_sec(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class YawHistory:
    """Recent (time, yaw) from /odom, to look up the yaw at an image time."""

    def __init__(self, keep_sec=2.0):
        self.keep = keep_sec
        self.t = []
        self.yaw = []           # unwrapped, so interpolation never crosses +-pi

    def add(self, t, yaw):
        if self.t and t <= self.t[-1]:
            return
        if self.yaw:
            yaw = self.yaw[-1] + wrap(yaw - self.yaw[-1])
        self.t.append(t)
        self.yaw.append(yaw)
        cut = bisect.bisect_left(self.t, t - self.keep)
        if cut > 0:
            del self.t[:cut]
            del self.yaw[:cut]

    def at(self, t):
        """Yaw at time t (interpolated); outside the history: the nearest end."""
        if not self.t:
            return None
        i = bisect.bisect_left(self.t, t)
        if i <= 0:
            return self.yaw[0]
        if i >= len(self.t):
            return self.yaw[-1]
        t0, t1 = self.t[i - 1], self.t[i]
        f = (t - t0) / (t1 - t0) if t1 > t0 else 0.0
        return self.yaw[i - 1] + f * (self.yaw[i] - self.yaw[i - 1])

    def latest(self):
        return self.yaw[-1] if self.yaw else None


class FollowCard(Node):

    def __init__(self):
        super().__init__('follow')

        def p(name, default):
            return self.declare_parameter(name, default).value

        self.targets = {int(i) for i in p('target_ids', [0])}
        self.tag_prefix = p('tag_prefix', 'tag36h11:')
        self.base_frame = p('base_frame', 'base_link')
        cmd_topic = p('cmd_topic', '/cmd_vel_stack')
        odom_topic = p('odom_topic', '/odom')
        command_topic = p('command_topic', '/card/command')
        state_topic = p('state_topic', '/program/state')
        rate_hz = p('rate_hz', 32.0)
        self.dt = 1.0 / rate_hz

        # turning
        self.k_turn = p('k_turn', 3.0)                  # rad/s per rad of heading error
        self.deadband = R(p('deadband_deg', 2.0))       # close enough: stop turning
        self.w_accel = p('w_accel', 6.0)                # rad/s^2, ramp of the turn rate
        self.lost_sec = p('lost_sec', 0.5)              # no target this long: stop turning
        self.odom_lost_sec = p('odom_lost_sec', 0.5)
        names = list(p('speed_names', ['slow', 'normal', 'fast']))
        w_maxes = list(p('speed_w_max', [0.8, 1.5, 2.5]))
        if len(names) != len(w_maxes):
            raise ValueError('speed_names and speed_w_max must have the same length')
        self.speed_presets = {str(n).strip().lower(): float(w) for n, w in zip(names, w_maxes)}
        self.speed_name = str(p('speed', 'normal')).strip().lower()
        if self.speed_name not in self.speed_presets:
            raise ValueError(f'speed {self.speed_name} is not one of {list(self.speed_presets)}')
        self.w_max = self.speed_presets[self.speed_name]
        self.start_enabled = p('start_enabled', True)        # True: follow from boot, no start needed

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.cmd_pub = self.create_publisher(Twist, cmd_topic, 10)
        self.state_pub = self.create_publisher(
            String, state_topic, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(TFMessage, '/tf', self.on_tf, 50)
        self.create_subscription(Odometry, odom_topic, self.on_odom, 50)
        self.create_subscription(String, command_topic, self.on_command, 10)   # volatile

        self.yaws = YawHistory()
        self.odom_rx = None             # monotonic time of the last /odom
        self.target_heading = None      # absolute odom yaw that points at the card
        self.target_id = None
        self.seen_rx = None             # monotonic time the card was last seen
        self.w = 0.0                    # current turn command
        self.idle_zero = 0
        self.last_state = None
        self.mode = 'FOLLOW' if self.start_enabled else 'IDLE'

        self.get_logger().info(
            f'follow: target tag {sorted(self.targets)} ({self.tag_prefix}), turn only | '
            f'k_turn {self.k_turn}, deadband {D(self.deadband):.1f} deg, speed {self.speed_name} '
            f'(w_max {self.w_max} rad/s), lost after {self.lost_sec} s\n'
            f'  commands on {command_topic}, state on {state_topic}, cmd on {cmd_topic} | '
            f'{"following" if self.mode == "FOLLOW" else "IDLE, waiting for start"}')
        self.create_timer(self.dt, self.tick)

    # ----------------------------------------------------------------- inputs

    def on_odom(self, msg):
        self.yaws.add(stamp_sec(msg.header.stamp), yaw_from_quat(msg.pose.pose.orientation))
        self.odom_rx = time.monotonic()

    def on_tf(self, msg):
        for tf in msg.transforms:
            name = tf.child_frame_id
            if not name.startswith(self.tag_prefix):
                continue
            try:
                tag_id = int(name[len(self.tag_prefix):])
            except ValueError:
                continue
            if tag_id in self.targets:
                self.update_target(tf, tag_id)

    def update_target(self, tag_tf, tag_id):
        """Card seen: bearing in base_link at the image time -> absolute odom heading."""
        cam_frame = tag_tf.header.frame_id
        try:
            # camera pose in base_link: static, latest, never waits
            bc = self.tf_buffer.lookup_transform(self.base_frame, cam_frame, rclpy.time.Time())
        except (LookupException, ConnectivityException, ExtrapolationException) as e:
            self.get_logger().warn(f'{self.base_frame} -> {cam_frame} lookup failed: {e}',
                                   throttle_duration_sec=2.0)
            return
        t, q = bc.transform.translation, bc.transform.rotation
        ct = tag_tf.transform.translation
        p_base = (Rotation.from_quat([q.x, q.y, q.z, q.w]).apply([ct.x, ct.y, ct.z])
                  + np.array([t.x, t.y, t.z]))
        bearing = math.atan2(p_base[1], p_base[0])             # + = card to the left
        yaw_then = self.yaws.at(stamp_sec(tag_tf.header.stamp))
        if yaw_then is None:
            return
        self.target_heading = yaw_then + bearing
        self.target_id = tag_id
        self.seen_rx = time.monotonic()

    def on_command(self, msg):
        word = msg.data.strip().lower()
        if word == 'start':
            if self.mode == 'FOLLOW':
                return
            self.mode = 'FOLLOW'
            self.get_logger().info('command start: following')
        elif word == 'estop':
            self.go_idle('command estop: stopped at once')
        elif word == 'stop':
            if self.mode == 'FOLLOW':
                self.mode = 'STOPPING'
                self.get_logger().info('command stop: slowing the turn down')
        elif word.startswith('speed_') and word[len('speed_'):] in self.speed_presets:
            self.speed_name = word[len('speed_'):]
            self.w_max = self.speed_presets[self.speed_name]
            self.get_logger().info(f'command {word}: w_max {self.w_max} rad/s')
        # any other word belongs to some other program: ignore it

    # ---------------------------------------------------------------- control

    def go_idle(self, why):
        self.mode = 'IDLE'
        self.w = 0.0
        self.publish(0.0)
        self.idle_zero = 5          # a few more zeros, then silence (joystick can drive)
        self.get_logger().info(f'{why} -> IDLE')

    def publish(self, w):
        cmd = Twist()
        cmd.angular.z = w
        self.cmd_pub.publish(cmd)

    def ramp_to(self, w_des):
        step = self.w_accel * self.dt
        self.w = clamp(w_des, self.w - step, self.w + step)
        self.publish(self.w)

    def publish_state_if_changed(self, seen):
        state = f'follow {self.mode} speed={self.speed_name}'
        if self.target_id is not None:
            state += f' target={self.target_id} {"seen" if seen else "lost"}'
        if state != self.last_state:
            self.state_pub.publish(String(data=state))
            self.last_state = state

    def tick(self):
        now = time.monotonic()
        seen = self.seen_rx is not None and now - self.seen_rx < self.lost_sec
        self.publish_state_if_changed(seen)

        if self.mode == 'IDLE':
            if self.idle_zero > 0:
                self.publish(0.0)
                self.idle_zero -= 1
            return

        if self.mode == 'STOPPING':
            self.ramp_to(0.0)
            if self.w == 0.0:
                self.go_idle('command stop')
            return

        # FOLLOW
        if self.odom_rx is None or now - self.odom_rx > self.odom_lost_sec:
            self.w = 0.0
            self.publish(0.0)
            self.get_logger().warn('no /odom, holding still', throttle_duration_sec=2.0)
            return
        if not seen or self.target_heading is None:
            self.ramp_to(0.0)
            return
        err = wrap(self.target_heading - self.yaws.latest())
        w_des = 0.0 if abs(err) < self.deadband else clamp(self.k_turn * err, -self.w_max, self.w_max)
        self.ramp_to(w_des)


def _stop_signal(*_):
    raise KeyboardInterrupt     # systemd stop (SIGTERM) -> same clean stop as Ctrl+C


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, _stop_signal)
    node = FollowCard()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.01)
    except KeyboardInterrupt:
        print('\n[stop] stopping robot')
    finally:
        for _ in range(5):
            node.cmd_pub.publish(Twist())
            time.sleep(0.05)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
