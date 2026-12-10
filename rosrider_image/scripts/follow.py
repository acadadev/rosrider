#!/usr/bin/env python3
"""
follow.py - follow a card (AprilTag): turn towards it, or come to a cube.

  follow_ids   (default [550]): turn in place to keep the card straight ahead. No driving.
  approach_ids (default [551, 552, 553, 554, 555, 556]): the six faces of ONE cube. Turn towards the
               cube and drive to it, stop stop_dist from the cube's centre. Any face (or
               several at once) counts; the centre is cube_size / 2 behind each face along
               the face's normal, faces seen in the same frame are averaged.
               cube_size 0 = treat them as flat cards (the tag itself is the target).
  If both are in view, the cube wins.

Looks for the cards in /tf (published by apriltag_ros, like the floor tags) and works out
the card's position in base_link at the image time. With the raw /odom pose at that time
this becomes an absolute card heading / position, so the camera delay never causes
overshoot, and control runs on /odom between frames.

Turning (both kinds), predictive: the card heading's rate of change is estimated
(smoothed over rate_tau) and the card is extrapolated to now; the turn command is that
rate (feed-forward) plus k_turn x the error to the predicted heading. Hysteresis: start
turning above start_deg off, turn until within stop_deg, stopping early by the roll after
the stop (|w| x t_coast). Short dropouts are bridged by the prediction for up to lost_sec.
Turn rate floor w_min (default 0: the driver closes the loop with friction compensation).

Driving (the cube): the cube centre's position in odom (smoothed over pos_tau) gives the
distance from the robot now. Speed k_v x (distance - stop_dist), up to v_max, scaled down
with the heading error and zero beyond drive_deg (turn first, then drive). Never below
v_min while driving: from standstill it jumps straight to v_min, then ramps up at v_accel.
Counts as arrived (and brakes at v_decel) once within stop_dist + the braking distance
v^2 / (2 v_decel), drives again once the card is resume_dist further away. Never reverses.
While driving it steers continuously towards the card.

Tag size matters: the distance comes from apriltag_ros, which assumes every tag is the
size in apriltag.yaml (0.12 m). Print the cube's tags at that size (cube side > 0.12 m).

Same program interface as carpet_driver.py:
  commands (std_msgs/String on /card/command):
    start                 IDLE -> FOLLOW
    stop / estop          zero, then IDLE (until the next start)
    speed_slow / speed_normal / speed_fast
                          max turn rate and drive speed (speed_w_max / speed_v_max), any time
  state (latched) on /program/state, e.g. "follow FOLLOW speed=normal target=cube seen 0.6m"
  publishes on /cmd_vel_stack (twist_mux, joystick has priority).
  Boots straight into FOLLOW (start_enabled, default true).
  In IDLE nothing is published (after a few zeros), so the joystick can drive.

Only run one program at a time: carpet_driver reacts to the same start/stop words.

  python3 follow.py --ros-args -p follow_ids:="[550]" -p approach_ids:="[551,552,553,554,555,556]" -p cube_size:=0.15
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


class PoseHistory:
    """Recent (time, x, y, yaw) from /odom, to look up the pose at an image time."""

    def __init__(self, keep_sec=2.0):
        self.keep = keep_sec
        self.t = []
        self.x = []
        self.y = []
        self.yaw = []           # unwrapped, so interpolation never crosses +-pi

    def add(self, t, x, y, yaw):
        if self.t and t <= self.t[-1]:
            return
        if self.yaw:
            yaw = self.yaw[-1] + wrap(yaw - self.yaw[-1])
        self.t.append(t)
        self.x.append(x)
        self.y.append(y)
        self.yaw.append(yaw)
        cut = bisect.bisect_left(self.t, t - self.keep)
        if cut > 0:
            for a in (self.t, self.x, self.y, self.yaw):
                del a[:cut]

    def at(self, t):
        """(x, y, yaw) at time t (interpolated); outside the history: the nearest end."""
        if not self.t:
            return None
        i = bisect.bisect_left(self.t, t)
        if i <= 0:
            return self.x[0], self.y[0], self.yaw[0]
        if i >= len(self.t):
            return self.x[-1], self.y[-1], self.yaw[-1]
        t0, t1 = self.t[i - 1], self.t[i]
        f = (t - t0) / (t1 - t0) if t1 > t0 else 0.0

        def lerp(a):
            return a[i - 1] + f * (a[i] - a[i - 1])
        return lerp(self.x), lerp(self.y), lerp(self.yaw)

    def latest(self):
        return (self.x[-1], self.y[-1], self.yaw[-1]) if self.t else None

    def latest_t(self):
        return self.t[-1] if self.t else None


class Card:
    """What we know about one card: heading + rate (for turning), position (for driving)."""

    def __init__(self, tag_id, approach):
        self.id = tag_id
        self.approach = approach
        self.t = None           # image time of the last sighting (robot clock)
        self.h = None           # heading from the robot at t (unwrapped odom yaw frame)
        self.rate = 0.0         # smoothed d(heading)/dt, rad/s
        self.pos = None         # smoothed position in odom, np.array([x, y])
        self.faces = 0          # cube faces averaged into the current image
        self.seen_rx = None     # monotonic time of the last sighting

    def fresh(self, now, lost_sec):
        return self.seen_rx is not None and now - self.seen_rx < lost_sec


class Follow(Node):

    def __init__(self):
        super().__init__('follow')

        def p(name, default):
            return self.declare_parameter(name, default).value

        follow_ids = [int(i) for i in p('follow_ids', [550])]
        approach_ids = [int(i) for i in p('approach_ids', [551, 552, 553, 554, 555, 556])]
        floor = int(p('floor_tag_count', 64))          # IDs 0..floor-1 are the floor (carpet) tags
        clash = sorted(i for i in follow_ids + approach_ids if 0 <= i < floor)
        if clash:
            raise ValueError(f'card IDs {clash} are floor tags (0..{floor - 1}): the robot would '
                             f'chase the carpet. Cards are 500+, e.g. 550-556.')
        self.cube_size = p('cube_size', 0.15)           # m: cube side; 0 = flat cards
        self.cards = {i: Card(i, False) for i in follow_ids}
        cube = Card('cube', True)                       # all faces are one target
        self.cards.update({i: cube for i in approach_ids})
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
        # driving (approach cards)
        self.stop_dist = p('stop_dist', 0.25)           # m: stop this far from the card
        self.resume_dist = p('resume_dist', 0.08)       # m: drive again once it is this much further
        self.arrive_tol = p('arrive_tol', 0.01)         # m: within stop_dist + this counts as there
        self.k_v = p('k_v', 1.0)                        # m/s per m of distance to go
        self.v_min = p('v_min', 0.0)                    # m/s: start at once with this, never slower
        self.drive_err = R(p('drive_deg', 30.0))        # only drive when the card is within this
        self.v_accel = p('v_accel', 0.3)                # m/s^2
        self.v_decel = p('v_decel', 0.8)                # m/s^2
        self.pos_tau = p('pos_tau', 0.15)               # s: smoothing of the card position
        # prediction
        self.rate_tau = p('rate_tau', 0.1)              # s: smoothing of the card's angular rate
        self.rate_dead = p('rate_deadband', 0.1)        # rad/s: slower than this counts as still
        self.lost_sec = p('lost_sec', 1.0)              # predict through dropouts this long, then stop
        self.odom_lost_sec = p('odom_lost_sec', 0.5)
        names = list(p('speed_names', ['slow', 'normal', 'fast']))
        w_maxes = list(p('speed_w_max', [1.0, 1.5, 2.5]))
        v_maxes = list(p('speed_v_max', [0.1, 0.2, 0.3]))
        if not len(names) == len(w_maxes) == len(v_maxes):
            raise ValueError('speed_names, speed_w_max and speed_v_max must have the same length')
        self.speed_presets = {str(n).strip().lower(): (float(w), float(v))
                              for n, w, v in zip(names, w_maxes, v_maxes)}
        self.speed_name = str(p('speed', 'normal')).strip().lower()
        if self.speed_name not in self.speed_presets:
            raise ValueError(f'speed {self.speed_name} is not one of {list(self.speed_presets)}')
        self.w_max, self.v_max = self.speed_presets[self.speed_name]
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

        self.poses = PoseHistory()
        self.odom_rx = None             # monotonic time of the last /odom
        self.active = None              # the card being followed (last chosen)
        self.dist = None                # distance to the active approach card now
        self.arrived = False
        self.turning = False
        self.w = 0.0                    # current turn command
        self.v = 0.0                    # current drive command
        self.idle_zero = 0
        self.last_state = None
        self.mode = 'FOLLOW' if self.start_enabled else 'IDLE'

        self.get_logger().info(
            f'follow: turn to {follow_ids}, come to cube {approach_ids} side {self.cube_size} m '
            f'({self.tag_prefix}) | '
            f'k_turn {self.k_turn}, w_min {self.w_min}, start {D(self.start_err):.1f} / stop '
            f'{D(self.stop_err):.1f} deg, t_coast {self.t_coast} s | stop {self.stop_dist} m from '
            f'the card, k_v {self.k_v}, v_min {self.v_min} | speed {self.speed_name} (w_max {self.w_max}, v_max '
            f'{self.v_max}), lost after {self.lost_sec} s\n'
            f'  commands on {command_topic}, state on {state_topic}, cmd on {cmd_topic} | '
            f'{"following" if self.mode == "FOLLOW" else "IDLE, waiting for start"}')
        self.create_timer(self.dt, self.tick)

    # ----------------------------------------------------------------- inputs

    def on_odom(self, msg):
        p = msg.pose.pose
        self.poses.add(stamp_sec(msg.header.stamp), p.position.x, p.position.y,
                       yaw_from_quat(p.orientation))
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
            card = self.cards.get(tag_id)
            if card is not None:
                self.update_card(tf, card)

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

    def update_card(self, tag_tf, card):
        """Card seen: its position in base_link at the image time -> heading, rate, position."""
        cb = self.camera_in_base(tag_tf.header.frame_id)
        if cb is None:
            return
        rot, trans = cb
        ct, cq = tag_tf.transform.translation, tag_tf.transform.rotation
        p_tag = rot.apply([ct.x, ct.y, ct.z]) + trans          # tag centre in base_link
        if card.approach and self.cube_size > 0.0:
            # cube centre: half a side behind the face, along the face normal pointing away
            # from the camera (works whichever way the tag frame's z axis is defined)
            n = rot.apply(Rotation.from_quat([cq.x, cq.y, cq.z, cq.w]).apply([0.0, 0.0, 1.0]))
            if np.dot(n, p_tag - trans) < 0.0:
                n = -n
            p_tag = p_tag + n * (0.5 * self.cube_size)
        px, py = p_tag[0], p_tag[1]
        t_img = stamp_sec(tag_tf.header.stamp)
        pose = self.poses.at(t_img)
        if pose is None:
            return
        x0, y0, yaw0 = pose
        h = yaw0 + math.atan2(py, px)                          # + = card to the left
        pos = np.array([x0 + math.cos(yaw0) * px - math.sin(yaw0) * py,
                        y0 + math.sin(yaw0) * px + math.cos(yaw0) * py])
        now = time.monotonic()
        if card.fresh(now, self.lost_sec) and card.t is not None:
            if t_img == card.t and card.approach:
                # another face of the cube in the same image: average it in
                card.faces += 1
                card.pos = card.pos + (pos - card.pos) / card.faces
                return
            if t_img <= card.t:
                return                                         # old or duplicate frame
            card.faces = 1
            dt = t_img - card.t
            h = card.h + wrap(h - card.h)                      # keep it continuous
            a = dt / (self.rate_tau + dt)
            card.rate += a * ((h - card.h) / dt - card.rate)
            b = dt / (self.pos_tau + dt)
            card.pos = card.pos + b * (pos - card.pos)
        else:
            card.rate = 0.0                                    # new sighting: no motion known yet
            card.pos = pos
            card.faces = 1
        card.t, card.h = t_img, h
        card.seen_rx = now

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
            self.w_max, self.v_max = self.speed_presets[self.speed_name]
            self.get_logger().info(f'command {word}: w_max {self.w_max} rad/s, v_max {self.v_max} m/s')
        # any other word belongs to some other program: ignore it

    # ---------------------------------------------------------------- control

    def go_idle(self, why):
        self.mode = 'IDLE'
        self.turning = False
        self.arrived = False
        self.w = 0.0
        self.v = 0.0
        self.publish()
        self.idle_zero = 5          # a few more zeros, then silence (joystick can drive)
        self.get_logger().info(f'{why} -> IDLE')

    def publish(self):
        cmd = Twist()
        cmd.linear.x = self.v
        cmd.angular.z = self.w
        self.cmd_pub.publish(cmd)

    def set_w(self, w_des):
        """Turn rate: zero at once, never between 0 and w_min, ramp above w_min."""
        if w_des == 0.0:
            self.w = 0.0
            return
        w_floor = sign(w_des) * min(self.w_min, abs(w_des))
        if sign(self.w) != sign(w_des) or abs(self.w) < self.w_min:
            self.w = w_floor                                   # break free at once
        step = self.w_accel * self.dt
        self.w = clamp(w_des, self.w - step, self.w + step)
        if abs(self.w) < self.w_min:
            self.w = w_floor

    def set_v(self, v_des):
        """Drive speed: never between 0 and v_min while driving (jump to it), ramp above,
        brake at v_decel."""
        if v_des > 0.0:
            v_des = max(v_des, self.v_min)
            self.v = max(self.v, self.v_min)                   # break free at once
        if v_des > self.v:
            self.v = min(v_des, self.v + self.v_accel * self.dt)
        else:
            self.v = max(v_des, self.v - self.v_decel * self.dt)

    def hold(self):
        self.turning = False
        self.set_w(0.0)
        self.set_v(0.0)
        self.publish()

    def publish_state_if_changed(self, now):
        state = f'follow {self.mode} speed={self.speed_name}'
        card = self.active
        if card is not None:
            state += f' target={card.id} {"seen" if card.fresh(now, self.lost_sec) else "lost"}'
            if card.approach and self.dist is not None:
                state += ' arrived' if self.arrived else f' {self.dist:.1f}m'
        if state != self.last_state:
            self.state_pub.publish(String(data=state))
            self.last_state = state

    def choose_card(self, now):
        """The approach card if one is in view, else a follow card; the latest seen wins."""
        fresh = [c for c in self.cards.values() if c.fresh(now, self.lost_sec) and c.h is not None]
        if not fresh:
            return None
        return max(fresh, key=lambda c: (c.approach, c.seen_rx))

    def tick(self):
        now = time.monotonic()
        card = self.choose_card(now)
        if card is not None and card is not self.active:
            self.active, self.arrived, self.turning = card, False, False
        if card is None or not card.approach:
            self.dist = None
        self.publish_state_if_changed(now)

        if self.mode == 'IDLE':
            if self.idle_zero > 0:
                self.publish()
                self.idle_zero -= 1
            return

        # FOLLOW
        if self.odom_rx is None or now - self.odom_rx > self.odom_lost_sec:
            self.w = self.v = 0.0
            self.turning = False
            self.publish()
            self.get_logger().warn('no /odom, holding still', throttle_duration_sec=2.0)
            return
        if card is None:
            self.hold()
            return

        x, y, yaw = self.poses.latest()
        t_now = self.poses.latest_t() + (now - self.odom_rx)   # robot clock

        if card.approach:
            # aim at where the card is now, seen from where the robot is now
            dx, dy = card.pos[0] - x, card.pos[1] - y
            self.dist = math.hypot(dx, dy)
            err = wrap(math.atan2(dy, dx) - yaw)
            rate = 0.0
            if self.arrived and self.dist > self.stop_dist + self.resume_dist:
                self.arrived = False
            elif not self.arrived and self.dist <= (self.stop_dist + self.arrive_tol
                                                    + self.v * self.v / (2.0 * self.v_decel)):
                self.arrived = True
                self.get_logger().info(f'{card.id}: arrived, {self.dist:.2f} m from its centre')
            v_des = 0.0
            if not self.arrived and abs(err) < self.drive_err:
                v_des = min(self.k_v * (self.dist - self.stop_dist), self.v_max)
                v_des *= 1.0 - abs(err) / self.drive_err       # less speed the more it is off
                v_des = max(v_des, 0.0)
            self.set_v(v_des)
            if self.v > 0.0:
                self.turning = True                            # steer continuously while driving
                self.set_w(clamp(self.k_turn * err, -self.w_max, self.w_max))
                self.publish()
                return
        else:
            # card heading predicted to now
            self.set_v(0.0)
            rate = card.rate if abs(card.rate) > self.rate_dead else 0.0
            rate = clamp(rate, -self.w_max, self.w_max)
            h_pred = card.h + rate * clamp(t_now - card.t, 0.0, self.lost_sec)
            err = h_pred - yaw

        # turning in place, with hysteresis
        if not self.turning and abs(err) > self.start_err:
            self.turning = True
        # Stop on where the robot will end up after the roll (w x t_coast), not where it is.
        # A card moving faster than w_min keeps it turning (smooth follow). A slower card can
        # only be caught up in steps of w_min: then stop half the start band ahead of it.
        if self.turning and abs(rate) < self.w_min and self.w != 0.0:
            ahead = sign(self.w) * (err + (rate - self.w) * self.t_coast)   # err after the roll
            lead = 0.5 * self.start_err if rate != 0.0 and sign(rate) == sign(self.w) else 0.0
            if ahead < self.stop_err - lead:
                self.turning = False
        if not self.turning:
            self.set_w(0.0)
            self.publish()
            return
        w_des = clamp(rate + self.k_turn * err, -self.w_max, self.w_max)
        if abs(rate) < self.w_min:
            w_des = sign(err) * max(abs(w_des), self.w_min)    # always towards the card
        self.set_w(w_des)
        self.publish()


def _stop_signal(*_):
    raise KeyboardInterrupt     # systemd stop (SIGTERM) -> same clean stop as Ctrl+C


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, _stop_signal)
    node = Follow()
    try:
        # spin(), not a spin_once() loop: each spin_once() builds a new wait set and timeout timer,
        # which cost ~1/3 of a Pi 4 core at 100 calls/s. SIGTERM/Ctrl+C still raise
        # KeyboardInterrupt here: the node's timers wake the wait several times a second.
        rclpy.spin(node)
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
