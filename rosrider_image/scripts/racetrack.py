#!/usr/bin/env python3
"""
racetrack.py - continuous racetrack (stadium) path on the AprilTag grid.

Path (clockwise, grid frame):
    top lane     y = y_top, x_left -> x_right, heading 0
    right half circle around (x_right, y_mid), r = (y_top - y_bot) / 2
    bottom lane  y = y_bot, x_right -> x_left, heading 180
    left half circle around (x_left, y_mid)
  defaults: straights x 0.5..3.25, lanes -0.125 / -0.625, r = 0.25 m
  (curve ends at x 0.25 / 3.5: 0.25 m from both end tag rows x 0 / 3.75).

Speed:
    straight       -> v_max
    last brake_dist before a curve: v_max -> v_entry (linear in distance)
    along the arc  : v_entry -> v_exit (default v_exit = v_entry: constant)
    after the arc  : accelerate on the straight at linear_accel

Steering: EKF pose (optionally pushed forward by pose_latency_sec),
curvature feed-forward + heading and lateral feedback, gains per metre:
    w = v * (kappa - k_heading * e_heading - k_lateral * e_lateral)
  kappa is looked up ahead: ff_preview_sec on the straight (start curving
  early) and ff_preview_exit_sec inside the curve (stop curving early, so
  motor lag doesn't over-turn the exit).

Commands (std_msgs/String on /card/command, e.g. from card_commander.py):
    start                 IDLE -> join the track (APPROACH) -> TRACK
    stop                  brake at linear_decel while steering, then IDLE
    estop                 zero speed at once, then IDLE
    speed_slow / speed_normal / speed_fast
                          switch speed preset (speed_names / speed_v_max / speed_v_entry),
                          accepted any time, the accel/decel ramp smooths the change
                          (APPROACH drives at the preset's v_entry unless approach_v > 0)
  In IDLE nothing is published on cmd_vel (after a few zeros), so the joystick can drive.
  start_enabled:=true skips the wait for 'start' at boot.

Start spin: when the program starts it turns spin_deg (360) in place on raw /odom
  (ramp like turn.py, odom scaled by spin_k_slip), then waits in IDLE for 'start'
  (or joins at once with start_enabled). start_spin:=false skips it.
EKF reset: in INIT, if the EKF disagrees with the tag pose for ekf_reset_sec while
  tags are fresh, the tag pose is sent to /set_pose so the EKF jumps to it.
  State (latched) on /program/state, e.g. "racetrack TRACK speed=normal".

  python3 racetrack.py --ros-args -p start_enabled:=true
  ros2 topic pub --once /card/command std_msgs/msg/String "{data: start}"
"""
import math
import signal
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String

D = math.degrees
R = math.radians


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def clamp(v, lo, hi):
    return max(min(v, hi), lo)


class Track:
    """Clockwise stadium path, parametrised by arc length s in [0, length)."""

    def __init__(self, x_left, x_right, y_top, y_bot):
        self.x0, self.x1 = x_left, x_right
        self.yt, self.yb = y_top, y_bot
        self.r = (y_top - y_bot) / 2.0
        self.ym = (y_top + y_bot) / 2.0
        self.ls = x_right - x_left
        self.la = math.pi * self.r
        self.length = 2.0 * (self.ls + self.la)
        self.s1 = self.ls                       # right arc starts
        self.s2 = self.ls + self.la             # bottom lane starts
        self.s3 = 2.0 * self.ls + self.la       # left arc starts

    def at(self, s):
        """-> (x, y, heading, curvature) at arc length s."""
        s %= self.length
        if s < self.s1:
            return self.x0 + s, self.yt, 0.0, 0.0
        if s < self.s2:
            th = math.pi / 2.0 - (s - self.s1) / self.r
            return (self.x1 + self.r * math.cos(th), self.ym + self.r * math.sin(th),
                    wrap(th - math.pi / 2.0), -1.0 / self.r)
        if s < self.s3:
            return self.x1 - (s - self.s2), self.yb, math.pi, 0.0
        th = -math.pi / 2.0 - (s - self.s3) / self.r
        return (self.x0 + self.r * math.cos(th), self.ym + self.r * math.sin(th),
                wrap(th - math.pi / 2.0), -1.0 / self.r)

    def segment(self, s):
        """-> ('straight', dist to next curve, dist since curve exit)
              or ('curve', fraction of arc done, None)"""
        s %= self.length
        if s < self.s1:
            return 'straight', self.s1 - s, s
        if s < self.s2:
            return 'curve', (s - self.s1) / self.la, None
        if s < self.s3:
            return 'straight', self.s3 - s, s - self.s2
        return 'curve', (s - self.s3) / self.la, None

    def candidates(self, x, y):
        """Closest-point arc length on each of the 4 segments."""
        out = [clamp(x - self.x0, 0.0, self.ls),
               self.s2 + clamp(self.x1 - x, 0.0, self.ls)]
        for cx, th0, s0 in ((self.x1, math.pi / 2.0, self.s1),
                            (self.x0, -math.pi / 2.0, self.s3)):
            u = (th0 - math.atan2(y - self.ym, x - cx)) % (2.0 * math.pi)
            if u > math.pi:
                u = math.pi if u < 1.5 * math.pi else 0.0
            out.append(s0 + u * self.r)
        return out


class Racetrack(Node):

    def __init__(self):
        super().__init__('racetrack')

        def p(name, default):
            return self.declare_parameter(name, default).value

        self.track = Track(p('x_left', 0.5), p('x_right', 3.25),
                           p('y_top', -0.125), p('y_bot', -0.625))
        rate_hz = p('rate_hz', 50.0)
        self.dt = 1.0 / rate_hz
        ekf_topic = p('ekf_topic', '/odometry/filtered_local')
        pose_topic = p('pose_topic', '/robot_pose_leveled')
        cmd_topic = p('cmd_topic', '/cmd_vel')

        # speed profile (boot values; the speed cards switch to the presets below)
        v_max = p('v_max', 0.4)
        v_entry = p('v_entry', 0.35)
        self.v_exit_param = p('v_exit', -1.0)       # < 0 -> same as v_entry (constant in curve)
        self.brake_dist_param = p('brake_dist', 0.25)
        self.v_blind = p('v_blind', 0.15)           # cap while tags are stale
        self.v_min = p('linear_min', 0.1)           # start speed (motors stall below)
        self.accel = p('linear_accel', 0.3)
        self.decel = p('linear_decel', 0.3)
        # speed presets for the speed cards: speed_<name> -> (v_max, v_entry)
        names = list(p('speed_names', ['slow', 'normal', 'fast']))
        preset_max = list(p('speed_v_max', [0.25, 0.4, 0.5]))
        preset_entry = list(p('speed_v_entry', [0.24, 0.35, 0.4]))
        if not len(names) == len(preset_max) == len(preset_entry):
            raise ValueError('speed_names, speed_v_max and speed_v_entry must have the same length')
        self.speed_presets = {str(n).strip().lower(): (float(a), float(b))
                              for n, a, b in zip(names, preset_max, preset_entry)}
        self.speed_name = next((n for n, (a, b) in self.speed_presets.items()
                                if abs(a - v_max) < 1e-6 and abs(b - v_entry) < 1e-6), 'custom')
        self.apply_speed(v_max, v_entry)
        # commands
        self.start_enabled = p('start_enabled', False)      # False: boot into IDLE, wait for 'start'
        command_topic = p('command_topic', '/card/command')
        state_topic = p('state_topic', '/program/state')
        # steering (gains per metre travelled)
        self.k_heading = p('k_heading', 5.0)        # 1/m
        self.k_lateral = p('k_lateral', 6.0)        # 1/m^2
        self.lat_clamp = p('lateral_clamp', 0.15)   # m
        self.head_clamp = R(p('heading_clamp_deg', 25.0))
        self.preview = p('ff_preview_sec', 0.15)            # curve entry: start curving early
        self.preview_exit = p('ff_preview_exit_sec', 0.35)  # curve exit: stop curving early
        self.kappa_blend = p('kappa_blend_m', 0.0)          # >0: soften curvature steps
        self.latency = p('pose_latency_sec', 0.0)           # >0: predict pose forward
        self.w_limit = p('w_limit', 2.5)
        # joining the path
        self.join_w = p('join_w', 1.0)
        self.join_start = R(p('join_start_deg', 45.0))
        self.join_done = R(p('join_done_deg', 15.0))
        self.join_lookahead = p('join_lookahead_m', 0.5)            # aim this far ahead along the track
        self.approach_v = p('approach_v', -1.0)                     # m/s onto the track, < 0 -> v_entry of the speed preset
        self.approach_done = p('approach_done_m', 0.05)             # |e_lat| below this ...
        self.approach_done_head = R(p('approach_done_deg', 20.0))   # ... and |e_head| below this -> TRACK
        self.ekf_agree_m = p('ekf_agree_m', 0.05)                   # INIT: EKF must match the tag pose
        self.ekf_agree = R(p('ekf_agree_deg', 5.0))
        # recovery: spin in place to find tags again
        self.recovery_w = p('recovery_w', -1.0)                     # cruise rad/s, < 0 -> spin_w (same turn as the start spin)
        self.recovery_max = R(p('recovery_max_deg', 360.0))         # give up after this much turning
        self.recovery_settle = p('recovery_settle_sec', 0.3)        # stand still once tags are back
        # start spin: one turn in place when the program starts (raw odom, like turn.py)
        self.start_spin = p('start_spin', True)
        self.spin_target = R(p('spin_deg', 360.0))
        self.spin_dir = 1.0 if p('spin_dir', 1.0) >= 0.0 else -1.0  # + left, - right
        self.spin_w_start = p('spin_w_start', 1.0)                  # rad/s, motors break free
        self.spin_w = p('spin_w', 2.5)                              # rad/s cruise
        self.spin_w_end = p('spin_w_end', 1.5)                      # rad/s at the end of the slow-down
        self.spin_accel = p('spin_accel', 6.0)                      # rad/s^2
        self.spin_decel_zone = R(p('spin_decel_deg', 40.0))
        self.spin_coast = R(p('spin_coast_deg', 12.0))              # stop this early, coast the rest
        self.spin_k_slip = p('spin_k_slip', 0.94)                   # true turn = odom turn * k_slip
        self.spin_timeout = p('spin_timeout_sec', 15.0)
        odom_topic = p('odom_topic', '/odom')
        # EKF reset: EKF disagrees with the tags at rest -> jump it to the tag pose
        self.ekf_reset = p('ekf_reset', True)
        self.ekf_reset_sec = p('ekf_reset_sec', 1.0)
        set_pose_topic = p('set_pose_topic', '/set_pose')
        # safety / stats
        self.ekf_lost_sec = p('ekf_lost_sec', 0.5)
        self.tag_slow_sec = p('tag_slow_sec', 1.0)
        self.tag_stop_sec = p('tag_stop_sec', 3.0)
        self.tag_fresh_sec = p('tag_fresh_sec', 0.3)
        self.exit_zone = p('exit_zone_m', 0.5)
        self.spike_deg = p('spike_log_deg', 25.0)

        self.cmd_pub = self.create_publisher(Twist, cmd_topic, 10)
        self.create_subscription(Odometry, ekf_topic, self.on_ekf, 10)
        self.create_subscription(PoseWithCovarianceStamped, pose_topic, self.on_pose, 20)
        self.create_subscription(String, command_topic, self.on_command, 10)    # volatile: never replayed
        self.create_subscription(Odometry, odom_topic, self.on_odom, 20)
        self.set_pose_pub = self.create_publisher(PoseWithCovarianceStamped, set_pose_topic, 10)
        self.state_pub = self.create_publisher(
            String, state_topic, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

        self.enabled = self.start_enabled
        self.idle_zero = 0          # zero commands still to send after going IDLE
        self.last_state = None
        self.ekf = None
        self.ekf_rx = None
        self.last_tag_rx = None
        self.tag_pose = None        # latest /robot_pose_leveled (x, y, yaw)
        self.pivoting = False
        self.rec_dir = -1.0         # recovery spin direction (+ left, - right)
        self.rec_turned = 0.0       # rad turned so far in this recovery (EKF yaw)
        self.rec_last_yaw = 0.0
        self.rec_t0 = 0.0
        self.rec_ramp_t0 = 0.0
        self.t_settle = 0.0
        self.tag_msg = None         # latest /robot_pose_leveled message (for the EKF reset)
        self.disagree_since = None  # INIT: EKF and tags disagree since (monotonic)
        self.last_reset = -1e9
        self.odom_yaw = None        # raw /odom yaw, for the start spin
        self.odom_rx = None
        self.spin_active = False
        self.spin_turned = 0.0      # odom rad turned in spin_dir
        self.spin_t0 = 0.0
        # SPIN IDLE INIT APPROACH TRACK STOPPING RECOVERY SETTLE NO_TAGS
        if self.start_spin:
            self.mode = 'SPIN'
        else:
            self.mode = 'INIT' if self.enabled else 'IDLE'
        self.s = None
        self.s_prev = None
        self.v = 0.0
        self.w_cmd = 0.0
        self.laps = 0
        self.lap_partial = True
        self.lap_armed = False
        self.stats = None
        self.last_warn = {}

        t = self.track
        presets = ', '.join(f'{n} {a}/{b}' for n, (a, b) in self.speed_presets.items())
        self.get_logger().info(
            f'racetrack: lap {t.length:.2f} m, r {t.r:.3f} m | speed {self.speed_name}: v_max '
            f'{self.v_max} -> v_entry {self.v_entry} over last {self.brake_dist:.2f} m -> v_exit '
            f'{self.v_exit} (curve w {self.v_entry / t.r:.2f} rad/s) | preview entry {self.preview}s '
            f'exit {self.preview_exit}s | latency {self.latency}s\n'
            f'  commands on {command_topic}, state on {state_topic} | presets: {presets} | '
            f'{"start spin " + str(round(D(self.spin_target))) + " deg, then " if self.start_spin else ""}'
            f'{"starting" if self.enabled else "IDLE, waiting for start"}')
        self.create_timer(self.dt, self.tick)

    # ----------------------------------------------------------------- commands

    def apply_speed(self, v_max, v_entry):
        """Set v_max / v_entry (and v_exit, brake_dist that follow from them)."""
        self.v_max, self.v_entry = v_max, v_entry
        self.v_exit = v_entry if self.v_exit_param < 0.0 else self.v_exit_param
        need = v_max * max(v_max - v_entry, 0.0) / self.decel
        self.brake_dist = max(self.brake_dist_param, need)
        if self.brake_dist > self.brake_dist_param + 1e-6:
            self.get_logger().info(f'brake_dist {self.brake_dist_param:.2f} -> {self.brake_dist:.2f} m '
                                   f'to stay within linear_decel {self.decel}')

    def on_command(self, msg):
        word = msg.data.strip().lower()
        if self.mode == 'SPIN' and word in ('start', 'stop', 'estop'):
            if word == 'start':
                if not self.enabled:
                    self.enabled = True
                    self.get_logger().info('command start: joining the track after the start spin')
            else:
                self.enabled = False
                self.go_idle(f'command {word} during the start spin')
            return
        if word == 'start':
            if self.enabled:
                return
            self.enabled = True
            self.mode = 'INIT'
            self.get_logger().info(f'command start (speed {self.speed_name}): joining the track')
        elif word == 'estop':
            self.enabled = False
            self.go_idle('command estop: stopped at once')
        elif word == 'stop':
            if not self.enabled:
                return
            self.enabled = False
            if self.mode in ('TRACK', 'APPROACH') and self.v > 0.0:
                self.mode = 'STOPPING'
                self.get_logger().info(f'command stop: braking from {self.v:.2f} m/s')
            else:
                self.go_idle('command stop')
        elif word.startswith('speed_') and word[len('speed_'):] in self.speed_presets:
            name = word[len('speed_'):]
            self.apply_speed(*self.speed_presets[name])
            self.speed_name = name
            self.get_logger().info(f'command {word}: v_max {self.v_max} v_entry {self.v_entry}')
        # any other word belongs to some other program: ignore it

    def go_idle(self, why):
        """Stop, report the partial lap, then go quiet on cmd_vel."""
        self.mode = 'IDLE'
        self.v = 0.0
        self.pivoting = False
        self.spin_active = False
        self.stop()
        self.idle_zero = 5          # a few more zero commands, then silence (joystick can drive)
        if self.stats is not None and self.stats['n'] > 0:
            self.lap_partial = True
            self.report_lap(time.monotonic())
        self.stats = None
        self.get_logger().info(f'{why} -> IDLE')

    def publish_state_if_changed(self):
        state = f'racetrack {self.mode} speed={self.speed_name}'
        if state != self.last_state:
            self.state_pub.publish(String(data=state))
            self.last_state = state

    # ------------------------------------------------------------------ helpers

    def on_ekf(self, msg):
        p = msg.pose.pose
        self.ekf = (p.position.x, p.position.y, yaw_from_quat(p.orientation))
        self.ekf_rx = time.monotonic()

    def on_odom(self, msg):
        yaw = yaw_from_quat(msg.pose.pose.orientation)
        if self.spin_active and self.odom_yaw is not None:
            self.spin_turned += wrap(yaw - self.odom_yaw) * self.spin_dir
        self.odom_yaw = yaw
        self.odom_rx = time.monotonic()

    def on_pose(self, msg):
        self.tag_msg = msg
        p = msg.pose.pose
        self.tag_pose = (p.position.x, p.position.y, yaw_from_quat(p.orientation))
        self.last_tag_rx = time.monotonic()

    def ekf_settled(self):
        """EKF pose agrees with the latest tag pose (it has converged)."""
        if self.ekf is None or self.tag_pose is None:
            return False
        ex, ey, eyaw = self.ekf
        tx, ty, tyaw = self.tag_pose
        return (math.hypot(ex - tx, ey - ty) < self.ekf_agree_m
                and abs(wrap(eyaw - tyaw)) < self.ekf_agree)

    def tag_age(self, now):
        return math.inf if self.last_tag_rx is None else now - self.last_tag_rx

    def publish(self, v, w):
        cmd = Twist()
        cmd.linear.x = v
        cmd.angular.z = w
        self.cmd_pub.publish(cmd)
        self.w_cmd = w

    def stop(self):
        self.publish(0.0, 0.0)

    def warn_every(self, now, key, text, period=2.0):
        if now - self.last_warn.get(key, 0.0) >= period:
            self.last_warn[key] = now
            self.get_logger().warn(text)

    def pose(self, now):
        """EKF pose, pushed forward by its age + pose_latency_sec using the last command."""
        x, y, yaw = self.ekf
        if self.latency > 0.0:
            age = (now - self.ekf_rx) + self.latency
            yaw = wrap(yaw + self.w_cmd * age)
            x += self.v * age * math.cos(yaw)
            y += self.v * age * math.sin(yaw)
        return x, y, yaw

    def project(self, x, y, yaw, s_hint):
        """Arc length of the path point the robot is on. With a hint, prefer
        continuity (never jump lanes); without one, prefer matching heading."""
        L = self.track.length
        best = None
        for s in self.track.candidates(x, y):
            px, py, h, _ = self.track.at(s)
            cost = (x - px) ** 2 + (y - py) ** 2
            if s_hint is None:
                cost += 0.02 * wrap(yaw - h) ** 2
            else:
                ds = (s - s_hint + L / 2.0) % L - L / 2.0
                cost += 0.05 * ds ** 2
            if best is None or cost < best[0]:
                best = (cost, s % L)
        return best[1]

    def errors(self, x, y, yaw):
        px, py, h, _ = self.track.at(self.s)
        e_lat = -(x - px) * math.sin(h) + (y - py) * math.cos(h)   # + = left of path (= outside in curves)
        e_head = wrap(yaw - h)                                       # + = pointing left of path
        return e_lat, e_head

    def profile_speed(self, s):
        seg, val, _ = self.track.segment(s)
        if seg == 'curve':
            return self.v_entry + (self.v_exit - self.v_entry) * val
        if val >= self.brake_dist:
            return self.v_max
        return self.v_entry + (self.v_max - self.v_entry) * (val / self.brake_dist)

    def kappa_ff(self, s):
        if self.kappa_blend <= 0.0:
            return self.track.at(s)[3]
        n = 7
        b = self.kappa_blend
        return sum(self.track.at(s - b + 2.0 * b * i / (n - 1))[3] for i in range(n)) / n

    def join(self, now, why):
        x, y, yaw = self.pose(now)
        self.s = self.project(x, y, yaw, None)
        self.s_prev = None
        e_lat, e_head = self.errors(x, y, yaw)
        self.lap_partial = True
        self.lap_armed = False
        self.stats = self.new_stats(now)
        self.pivoting = False
        if abs(e_lat) < self.approach_done and abs(e_head) < self.approach_done_head:
            self.mode = 'TRACK'
            self.v = self.v_min
        else:
            self.mode = 'APPROACH'
            self.v = 0.0
        self.get_logger().info(f'{why}: joining at s={self.s:.2f} m, off path {e_lat * 100:+.1f} cm, '
                               f'heading {D(e_head):+.1f} deg -> {self.mode}')

    # -------------------------------------------------------------------- loop

    def tick(self):
        now = time.monotonic()
        self.publish_state_if_changed()

        if self.mode == 'SPIN':
            self.spin_tick(now)
            return

        if self.mode == 'IDLE':
            if self.idle_zero > 0:
                self.stop()
                self.idle_zero -= 1
            return

        if self.mode == 'STOPPING':     # brake on the line, then IDLE
            self.v = max(0.0, self.v - self.decel * self.dt)
            if self.v < self.v_min or self.ekf_rx is None or now - self.ekf_rx > self.ekf_lost_sec:
                self.go_idle('stopped')
                return
            x, y, yaw = self.pose(now)
            self.s = self.project(x, y, yaw, self.s)
            e_lat, e_head = self.errors(x, y, yaw)
            self.publish(self.v, self.steer(e_lat, e_head))
            return

        if self.mode == 'INIT':
            missing = []
            if self.ekf is None:
                missing.append('EKF')
            if self.tag_age(now) > self.tag_fresh_sec:
                missing.append('fresh tags')
            elif not self.ekf_settled():
                missing.append('EKF to agree with tags')
                if self.ekf is not None:
                    self.maybe_reset_ekf(now)
            else:
                self.disagree_since = None
            if self.cmd_pub.get_subscription_count() == 0:
                missing.append('a cmd_vel subscriber')
            if missing:
                self.warn_every(now, 'init', 'waiting for: ' + ', '.join(missing))
                return
            self.join(now, 'start')
            return

        if now - self.ekf_rx > self.ekf_lost_sec:
            self.v = 0.0
            self.stop()
            self.warn_every(now, 'ekf', 'EKF stale, holding still')
            return

        tag_age = self.tag_age(now)
        if self.mode in ('RECOVERY', 'SETTLE', 'NO_TAGS'):
            self.recover(now, tag_age)
            return
        if tag_age > self.tag_stop_sec:
            self.v = 0.0
            self.stop()
            self.start_recovery(now, tag_age)
            return

        x, y, yaw = self.pose(now)
        self.s = self.project(x, y, yaw, self.s)
        e_lat, e_head = self.errors(x, y, yaw)

        if self.mode == 'APPROACH':
            if self.approach(x, y, yaw, e_lat, e_head, tag_age):
                return
            # on the line and lined up: fall through and track from this tick on

        if abs(e_head) > R(60.0):
            self.join(now, f'heading error {D(e_head):+.0f} deg')
            return
        if abs(e_head) > R(self.spike_deg):
            self.warn_every(now, 'spike', f'heading error {D(e_head):+.0f} deg at s={self.s:.2f} '
                                          f'(x {x:.2f} y {y:.2f}) tag age {tag_age:.2f}s', 0.5)

        # speed
        v_target = self.profile_speed(self.s)
        if tag_age > self.tag_slow_sec:
            v_target = min(v_target, self.v_blind)
        if self.v < v_target:
            self.v = min(v_target, self.v + self.accel * self.dt)
        else:
            self.v = max(v_target, self.v - self.decel * self.dt)

        self.publish(self.v, self.steer(e_lat, e_head))
        self.update_lap(now, e_lat, e_head)

    def steer(self, e_lat, e_head):
        """Turn rate for the current s and v: curvature feed-forward (entry looks ahead
        ff_preview_sec, inside the curve ff_preview_exit_sec) + heading/lateral feedback."""
        in_curve = self.track.segment(self.s)[0] == 'curve'
        t_prev = self.preview_exit if in_curve else self.preview
        kappa = self.kappa_ff(self.s + self.v * t_prev)
        e_lat_c = clamp(e_lat, -self.lat_clamp, self.lat_clamp)
        e_head_c = clamp(e_head, -self.head_clamp, self.head_clamp)
        w = self.v * (kappa - self.k_heading * e_head_c - self.k_lateral * e_lat_c)
        return clamp(w, -self.w_limit, self.w_limit)

    def approach(self, x, y, yaw, e_lat, e_head, tag_age):
        """Drive onto the track towards a point join_lookahead_m ahead of the nearest
        point (not along the local track direction). Pivot first if that point is
        more than join_start_deg off. Returns False once on the line -> TRACK."""
        if abs(e_lat) < self.approach_done and abs(e_head) < self.approach_done_head:
            self.mode = 'TRACK'
            self.pivoting = False
            self.v = max(self.v, self.v_min)
            self.get_logger().info(f'on the line at s={self.s:.2f} m, tracking')
            return False

        ahead = max(self.join_lookahead, abs(e_lat))
        px, py, _, _ = self.track.at(self.s + ahead)
        dx, dy = px - x, py - y
        err = wrap(math.atan2(dy, dx) - yaw)            # + = target is to the left

        if abs(err) > self.join_start or (self.pivoting and abs(err) > self.join_done):
            if not self.pivoting:
                self.get_logger().info(f'approach: pivoting {D(err):+.0f} deg towards the track')
            self.pivoting = True
            self.v = 0.0
            self.publish(0.0, math.copysign(self.join_w, err))
            return True
        self.pivoting = False

        v_app = self.approach_v if self.approach_v > 0.0 else self.v_entry
        v_target = v_app if tag_age <= self.tag_slow_sec else min(v_app, self.v_blind)
        if self.v < v_target:
            self.v = min(v_target, max(self.v, self.v_min) + self.accel * self.dt)
        else:
            self.v = max(v_target, self.v - self.decel * self.dt)
        w = self.v * 2.0 * math.sin(err) / max(math.hypot(dx, dy), 1e-3)   # pure pursuit
        self.publish(self.v, clamp(w, -self.w_limit, self.w_limit))
        return True

    # ------------------------------------------------------- start spin / EKF reset

    def spin_tick(self, now):
        """One turn in place on raw odom: ramp up, cruise, slow down, stop early and coast."""
        if not self.spin_active:
            missing = []
            if self.odom_yaw is None:
                missing.append('odom')
            if self.cmd_pub.get_subscription_count() == 0:
                missing.append('a cmd_vel subscriber')
            if missing:
                self.warn_every(now, 'spin', 'start spin waiting for: ' + ', '.join(missing))
                return
            self.spin_active = True
            self.spin_turned = 0.0
            self.spin_t0 = now
            self.get_logger().info(f'start spin: {D(self.spin_target):.0f} deg '
                                   f'{"left" if self.spin_dir > 0 else "right"}')

        remaining = self.spin_target - self.spin_turned * self.spin_k_slip
        if remaining <= self.spin_coast:
            self.end_spin(now, 'done')
            return
        if now - self.spin_t0 > self.spin_timeout:
            self.end_spin(now, 'timed out')
            return
        if now - self.odom_rx > self.ekf_lost_sec:
            self.end_spin(now, 'stopped, odom lost')
            return
        self.publish(0.0, self.spin_dir * self.spin_rate(now - self.spin_t0, remaining, self.spin_w))

    def spin_rate(self, t, remaining, cruise):
        """Turn-in-place profile shared by the start spin and recovery: kick at spin_w_start,
        ramp at spin_accel to cruise, slow to spin_w_end over the last spin_decel_deg."""
        w = min(cruise, self.spin_w_start + self.spin_accel * t)
        if remaining < self.spin_decel_zone:
            frac = (remaining - self.spin_coast) / max(self.spin_decel_zone - self.spin_coast, 1e-6)
            w = min(w, self.spin_w_end + (cruise - self.spin_w_end) * frac)
        return max(w, min(self.spin_w_end, cruise))

    def end_spin(self, now, why):
        self.spin_active = False
        self.stop()
        self.get_logger().info(f'start spin {why}: {D(self.spin_turned * self.spin_k_slip):.0f} deg '
                               f'in {now - self.spin_t0:.1f} s')
        if self.enabled:
            self.mode = 'INIT'
        else:
            self.mode = 'IDLE'
            self.idle_zero = 5
            self.get_logger().info('IDLE, waiting for start')

    def maybe_reset_ekf(self, now):
        """INIT, tags fresh but the EKF disagrees: after ekf_reset_sec send the tag pose
        to /set_pose (robot_localization jumps to it). At most every 2 s."""
        if not self.ekf_reset or self.tag_msg is None:
            return
        if self.disagree_since is None:
            self.disagree_since = now
            return
        if now - self.disagree_since < self.ekf_reset_sec or now - self.last_reset < 2.0:
            return
        ex, ey, eyaw = self.ekf
        tx, ty, tyaw = self.tag_pose
        self.set_pose_pub.publish(self.tag_msg)
        self.last_reset = now
        self.disagree_since = None
        self.get_logger().warn(f'EKF off the tags by {100 * math.hypot(ex - tx, ey - ty):.0f} cm, '
                               f'{D(wrap(eyaw - tyaw)):+.0f} deg: reset to the tag pose')

    # ---------------------------------------------------------------- recovery

    def start_recovery(self, now, tag_age):
        """Tags lost too long: spin in place towards the middle of the track to find them."""
        x, y, yaw = self.ekf
        t = self.track
        cx, cy = (t.x0 + t.x1) / 2.0, t.ym
        err = wrap(math.atan2(cy - y, cx - x) - yaw)
        self.rec_dir = 1.0 if err > 0.0 else -1.0
        self.rec_turned = 0.0
        self.rec_last_yaw = yaw
        self.rec_t0 = now
        self.rec_ramp_t0 = now
        self.mode = 'RECOVERY'
        self.get_logger().warn(f'no tags for {tag_age:.1f} s: recovery, spinning '
                               f'{"left" if self.rec_dir > 0 else "right"} at {self.rec_cruise():.2f} rad/s')

    def rec_cruise(self):
        return self.recovery_w if self.recovery_w > 0.0 else self.spin_w

    def recover(self, now, tag_age):
        if self.mode == 'NO_TAGS':                  # gave up: hold still until tags come back
            self.stop()
            if tag_age < self.tag_fresh_sec:
                self.join(now, 'tags back')
            return

        if self.mode == 'SETTLE':                   # tags seen while spinning: stand still a moment
            self.stop()
            if now - self.t_settle < self.recovery_settle:
                return
            if tag_age < self.tag_slow_sec:
                self.join(now, f'tags back after {D(self.rec_turned):.0f} deg')
            else:
                self.mode = 'RECOVERY'              # lost them again: keep spinning
                self.rec_last_yaw = self.ekf[2]
                self.rec_ramp_t0 = now              # ramp up again from standstill
            return

        # RECOVERY: spin until tags are seen, or give up after recovery_max
        if tag_age < self.tag_fresh_sec:
            self.stop()
            self.mode = 'SETTLE'
            self.t_settle = now
            return
        yaw = self.ekf[2]
        self.rec_turned += abs(wrap(yaw - self.rec_last_yaw))
        self.rec_last_yaw = yaw
        remaining = self.recovery_max - self.rec_turned
        timed_out = now - self.rec_t0 > self.spin_timeout
        if remaining <= self.spin_coast or timed_out:
            self.stop()
            self.mode = 'NO_TAGS'
            self.get_logger().warn(f'recovery: no tags after {D(self.rec_turned):.0f} deg, '
                                   f'holding still until they come back')
            return
        self.publish(0.0, self.rec_dir * self.spin_rate(now - self.rec_ramp_t0, remaining, self.rec_cruise()))

    # -------------------------------------------------------------------- laps

    def new_stats(self, now):
        return {'t0': now, 'n': 0, 'sq': 0.0, 'head': 0.0, 'tags': 0,
                'straight_max': 0.0, 'curve_max': 0.0, 'curve_sum': 0.0, 'curve_n': 0,
                'exit_max': 0.0, 'exit_head': 0.0, 'exit_sum': 0.0, 'exit_n': 0}

    def update_lap(self, now, e_lat, e_head):
        L = self.track.length
        if (self.s_prev is not None and self.s_prev > L - 0.5 and self.s < 0.5
                and self.lap_armed):
            self.report_lap(now)
            self.lap_partial = False
            self.lap_armed = False
            self.stats = self.new_stats(now)
        if 0.4 * L < self.s < 0.6 * L:
            self.lap_armed = True
        self.s_prev = self.s

        st = self.stats
        st['n'] += 1
        st['sq'] += e_lat ** 2
        st['head'] = max(st['head'], abs(e_head))
        st['tags'] += self.tag_age(now) < self.tag_fresh_sec
        seg, _, since_exit = self.track.segment(self.s)
        if seg == 'curve':
            st['curve_max'] = max(st['curve_max'], abs(e_lat))
            st['curve_sum'] += e_lat
            st['curve_n'] += 1
        else:
            st['straight_max'] = max(st['straight_max'], abs(e_lat))
            if since_exit < self.exit_zone:
                st['exit_max'] = max(st['exit_max'], abs(e_lat))
                st['exit_head'] = max(st['exit_head'], abs(e_head))
                st['exit_sum'] += e_lat
                st['exit_n'] += 1

    def report_lap(self, now):
        st = self.stats
        n = max(st['n'], 1)
        t = now - st['t0']
        if self.lap_partial:
            head = f'partial lap {t:5.2f} s'
        else:
            self.laps += 1
            head = f'lap {self.laps}: {t:5.2f} s ({self.track.length / t:.2f} m/s)'
        curve_mean = st['curve_sum'] / st['curve_n'] if st['curve_n'] else 0.0
        exit_mean = st['exit_sum'] / st['exit_n'] if st['exit_n'] else 0.0
        self.get_logger().info(
            f'{head} | rms {100 * math.sqrt(st["sq"] / n):.1f} cm | '
            f'straights max {100 * st["straight_max"]:.1f} | '
            f'curves max {100 * st["curve_max"]:.1f} mean {100 * curve_mean:+.1f} | '
            f'exit max {100 * st["exit_max"]:.1f} mean {100 * exit_mean:+.1f} cm '
            f'{D(st["exit_head"]):.0f} deg | heading max {D(st["head"]):.0f} deg | '
            f'tags {100 * st["tags"] / n:.0f}%   (mean: - = inside, + = outside)')


def _stop_signal(*_):
    raise KeyboardInterrupt     # systemd stop (SIGTERM) -> same clean stop as Ctrl+C


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, _stop_signal)
    node = Racetrack()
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
