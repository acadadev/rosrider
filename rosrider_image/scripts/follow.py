#!/usr/bin/env python3
"""
follow.py - turn in place to keep a card (AprilTag) straight ahead. No driving.

Looks for the target tag(s) in /tf (published by apriltag_ros, like the floor tags) and
works out its bearing in base_link at the image time. With the raw /odom yaw at that
time this becomes an absolute card heading, so the camera delay never causes overshoot.

Predictive: the card heading's rate of change is estimated (smoothed over rate_tau) and
the card is extrapolated to now; the turn command is that rate (feed-forward) plus
k_turn x the error to the predicted heading. A steadily moving card is followed with a
steady turn instead of catch-up / stop / catch-up. Short dropouts (blur, edge of the
fisheye) are bridged by the prediction for up to lost_sec.

Turn rate floor w_min (default 0: the driver closes the loop with friction compensation;
set it to the break-free rate for a driver without that):
  - any turn is at least w_min,
  - hysteresis: start turning only above start_deg off, then turn until within stop_deg,
  - stop early by the predicted roll after the stop (|w| x t_coast),
so it neither creeps nor hunts around the card.

Same program interface as racetrack.py:
  commands (std_msgs/String on /card/command):
    start                 IDLE -> FOLLOW
    stop / estop          zero, then IDLE (until the next start)
    speed_slow / speed_normal / speed_fast
                          max turn rate (speed_names / speed_w_max), any time
  state (latched) on /program/state, e.g. "follow FOLLOW speed=normal target=0 seen"
  publishes on /cmd_vel_stack (twist_mux, joystick has priority).
  Boots straight into FOLLOW (start_enabled, default true): turns as soon as it sees the card.
  In IDLE nothing is published (after a few zeros), so the joystick can drive.

Only run one program at a time: racetrack reacts to the same start/stop words.

  python3 follow.py --ros-args -p target_ids:="[0]"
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
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from scipy.spatial.transform import Rotation
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, ConnectivityException, ExtrapolationException, LookupException

D = math.degrees
R = math.radians


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def clamp(v, lo, hi):
    return max(min(v, hi), lo)


def sign(v):
    return 1.0 if v >= 0.0 else -1.0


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

    def latest_t(self):
        return self.t[-1] if self.t else None


class Follow(Node):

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
        self.k_turn = p('k_turn', 5.0)                  # rad/s per rad of heading error
        self.w_min = p('w_min', 0.0)                    # rad/s floor; 0 for a closed-loop driver
        self.start_err = R(p('start_deg', 5.0))         # start turning when the card is this far off
        self.stop_err = R(p('stop_deg', 1.5))           # ... and turn until it is within this
        self.t_coast = p('t_coast', 0.1)                # s: stop early by |w| x t_coast (roll after stop)
        self.w_accel = p('w_accel', 10.0)               # rad/s^2, ramp above w_min
        # prediction
        self.rate_tau = p('rate_tau', 0.1)              # s: smoothing of the card's angular rate
        self.rate_dead = p('rate_deadband', 0.1)        # rad/s: slower than this counts as still
        self.lost_sec = p('lost_sec', 1.0)              # predict through dropouts this long, then stop
        self.odom_lost_sec = p('odom_lost_sec', 0.5)
        names = list(p('speed_names', ['slow', 'normal', 'fast']))
        w_maxes = list(p('speed_w_max', [1.0, 1.5, 2.5]))
        if len(names) != len(w_maxes):
            raise ValueError('speed_names and speed_w_max must have the same length')
        self.speed_presets = {str(n).strip().lower(): float(w) for n, w in zip(names, w_maxes)}
        self.speed_name = str(p('speed', 'normal')).strip().lower()
        if self.speed_name not in self.speed_presets:
            raise ValueError(f'speed {self.speed_name} is not one of {list(self.speed_presets)}')
        self.w_max = self.speed_presets[self.speed_name]
        self.start_enabled = p('start_enabled', True)        # True: follow from boot, no start needed

        # only the static camera -> base_link chain is needed from TF: read /tf_static ourselves
        # (a full TransformListener would parse every /tf message a second time in Python)
        self.tf_buffer = Buffer()
        self.cam_base = {}              # camera frame -> (Rotation, translation) of the camera in base
        static_qos = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(TFMessage, '/tf_static', self.on_tf_static, static_qos)
        self.create_subscription(TFMessage, '/tf', self.on_tf, 50)
        self.create_subscription(Odometry, odom_topic, self.on_odom, 50)
        self.create_subscription(String, command_topic, self.on_command, 10)   # volatile
        self.cmd_pub = self.create_publisher(Twist, cmd_topic, 10)
        self.state_pub = self.create_publisher(
            String, state_topic, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

        self.yaws = YawHistory()
        self.odom_rx = None             # monotonic time of the last /odom
        self.card_t = None              # image time of the last sighting (robot clock)
        self.card_h = None              # card heading (unwrapped odom yaw) at card_t
        self.card_rate = 0.0            # smoothed d(card heading)/dt, rad/s
        self.target_id = None
        self.seen_rx = None             # monotonic time the card was last seen
        self.turning = False
        self.w = 0.0                    # current turn command
        self.idle_zero = 0
        self.last_state = None
        self.mode = 'FOLLOW' if self.start_enabled else 'IDLE'

        self.get_logger().info(
            f'follow: target tag {sorted(self.targets)} ({self.tag_prefix}), turn only | '
            f'k_turn {self.k_turn}, w_min {self.w_min}, start {D(self.start_err):.1f} / stop '
            f'{D(self.stop_err):.1f} deg, t_coast {self.t_coast} s, rate_tau {self.rate_tau} s, '
            f'speed {self.speed_name} (w_max {self.w_max}), lost after {self.lost_sec} s\n'
            f'  commands on {command_topic}, state on {state_topic}, cmd on {cmd_topic} | '
            f'{"following" if self.mode == "FOLLOW" else "IDLE, waiting for start"}')
        self.create_timer(self.dt, self.tick)

    # ----------------------------------------------------------------- inputs

    def on_odom(self, msg):
        self.yaws.add(stamp_sec(msg.header.stamp), yaw_from_quat(msg.pose.pose.orientation))
        self.odom_rx = time.monotonic()

    def on_tf_static(self, msg):
        for tf in msg.transforms:
            self.tf_buffer.set_transform_static(tf, 'follow')
        self.cam_base.clear()           # chain may have changed: look it up again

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
                self.update_card(tf, tag_id)

    def camera_in_base(self, cam_frame):
        if cam_frame not in self.cam_base:
            try:
                bc = self.tf_buffer.lookup_transform(self.base_frame, cam_frame, rclpy.time.Time())
            except (LookupException, ConnectivityException, ExtrapolationException) as e:
                self.get_logger().warn(f'{self.base_frame} -> {cam_frame} lookup failed: {e}',
                                       throttle_duration_sec=2.0)
                return None
            t, q = bc.transform.translation, bc.transform.rotation
            self.cam_base[cam_frame] = (Rotation.from_quat([q.x, q.y, q.z, q.w]),
                                        np.array([t.x, t.y, t.z]))
        return self.cam_base[cam_frame]

    def update_card(self, tag_tf, tag_id):
        """Card seen: bearing in base_link at the image time -> absolute heading + its rate."""
        cb = self.camera_in_base(tag_tf.header.frame_id)
        if cb is None:
            return
        rot, trans = cb
        ct = tag_tf.transform.translation
        p_base = rot.apply([ct.x, ct.y, ct.z]) + trans
        bearing = math.atan2(p_base[1], p_base[0])             # + = card to the left
        t_img = stamp_sec(tag_tf.header.stamp)
        yaw_then = self.yaws.at(t_img)
        if yaw_then is None:
            return
        h = yaw_then + bearing
        now = time.monotonic()
        fresh = self.seen_rx is not None and now - self.seen_rx < self.lost_sec
        if fresh and self.card_t is not None and t_img > self.card_t:
            h = self.card_h + wrap(h - self.card_h)            # keep it continuous
            dt = t_img - self.card_t
            raw = (h - self.card_h) / dt
            a = dt / (self.rate_tau + dt)
            self.card_rate += a * (raw - self.card_rate)
        elif not fresh:
            self.card_rate = 0.0                               # new sighting: no motion known yet
        elif t_img <= self.card_t:
            return                                             # old or duplicate frame
        self.card_t, self.card_h = t_img, h
        self.target_id = tag_id
        self.seen_rx = now

    def on_command(self, msg):
        word = msg.data.strip().lower()
        if word == 'start':
            if self.mode == 'FOLLOW':
                return
            self.mode = 'FOLLOW'
            self.get_logger().info('command start: following')
        elif word in ('stop', 'estop'):
            self.go_idle(f'command {word}')
        elif word.startswith('speed_') and word[len('speed_'):] in self.speed_presets:
            self.speed_name = word[len('speed_'):]
            self.w_max = self.speed_presets[self.speed_name]
            self.get_logger().info(f'command {word}: w_max {self.w_max} rad/s')
        # any other word belongs to some other program: ignore it

    # ---------------------------------------------------------------- control

    def go_idle(self, why):
        self.mode = 'IDLE'
        self.turning = False
        self.w = 0.0
        self.publish(0.0)
        self.idle_zero = 5          # a few more zeros, then silence (joystick can drive)
        self.get_logger().info(f'{why} -> IDLE')

    def publish(self, w):
        cmd = Twist()
        cmd.angular.z = w
        self.cmd_pub.publish(cmd)

    def command(self, w_des):
        """Publish a turn rate: zero at once, never between 0 and w_min, ramp above w_min."""
        if w_des == 0.0:
            self.w = 0.0
        else:
            w_floor = sign(w_des) * min(self.w_min, abs(w_des))
            if sign(self.w) != sign(w_des) or abs(self.w) < self.w_min:
                self.w = w_floor                               # break free at once
            step = self.w_accel * self.dt
            self.w = clamp(w_des, self.w - step, self.w + step)
            if abs(self.w) < self.w_min:
                self.w = w_floor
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

        # FOLLOW
        if self.odom_rx is None or now - self.odom_rx > self.odom_lost_sec:
            self.turning = False
            self.command(0.0)
            self.get_logger().warn('no /odom, holding still', throttle_duration_sec=2.0)
            return
        if not seen or self.card_h is None:
            self.turning = False
            self.command(0.0)
            return

        # card heading predicted to now (robot clock: latest odom stamp + its age)
        t_now = self.yaws.latest_t() + (now - self.odom_rx)
        rate = self.card_rate if abs(self.card_rate) > self.rate_dead else 0.0
        rate = clamp(rate, -self.w_max, self.w_max)
        h_pred = self.card_h + rate * clamp(t_now - self.card_t, 0.0, self.lost_sec)
        err = h_pred - self.yaws.latest()

        if not self.turning and abs(err) > self.start_err:
            self.turning = True
        # Stop on where the robot will end up after the roll (w x t_coast), not where it is.
        # A card moving faster than w_min keeps it turning (smooth follow). A slower card can
        # only be caught up in steps of w_min: then stop half the start band ahead of it, so
        # the steps are long and few instead of short and many.
        if self.turning and abs(rate) < self.w_min and self.w != 0.0:
            ahead = sign(self.w) * (err + (rate - self.w) * self.t_coast)   # err after the roll
            lead = 0.5 * self.start_err if rate != 0.0 and sign(rate) == sign(self.w) else 0.0
            if ahead < self.stop_err - lead:
                self.turning = False
        if not self.turning:
            self.command(0.0)
            return
        w_des = clamp(rate + self.k_turn * err, -self.w_max, self.w_max)
        if abs(rate) < self.w_min:
            w_des = sign(err) * max(abs(w_des), self.w_min)    # always towards the card
        self.command(w_des)


def _stop_signal(*_):
    raise KeyboardInterrupt     # systemd stop (SIGTERM) -> same clean stop as Ctrl+C


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, _stop_signal)
    node = Follow()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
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
