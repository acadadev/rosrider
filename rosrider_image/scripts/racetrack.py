#!/usr/bin/env python3
"""
racetrack.2.py - continuous racetrack (stadium) path on the AprilTag grid.

Path (clockwise, grid frame):
    top lane     y = y_top, x_left -> x_right, heading 0
    right half circle around (x_right, y_mid), r = (y_top - y_bot) / 2
    bottom lane  y = y_bot, x_right -> x_left, heading 180
    left half circle around (x_left, y_mid)
  defaults: straights x 0.75..3.25, lanes -0.125 / -0.625, r = 0.25 m.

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

  python3 racetrack.2.py
  python3 racetrack.2.py --ros-args -p v_max:=0.5 -p v_entry:=0.4
"""
import math
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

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

        self.track = Track(p('x_left', 0.75), p('x_right', 3.25),
                           p('y_top', -0.125), p('y_bot', -0.625))
        rate_hz = p('rate_hz', 50.0)
        self.dt = 1.0 / rate_hz
        ekf_topic = p('ekf_topic', '/odometry/filtered_local')
        pose_topic = p('pose_topic', '/robot_pose_leveled')
        cmd_topic = p('cmd_topic', '/cmd_vel')

        # speed profile
        self.v_max = p('v_max', 0.4)
        self.v_entry = p('v_entry', 0.35)
        v_exit = p('v_exit', -1.0)                  # < 0 -> same as v_entry (constant in curve)
        self.v_exit = self.v_entry if v_exit < 0.0 else v_exit
        brake_dist = p('brake_dist', 0.25)
        self.v_blind = p('v_blind', 0.15)           # cap while tags are stale
        self.v_min = p('linear_min', 0.1)           # start speed (motors stall below)
        self.accel = p('linear_accel', 0.3)
        self.decel = p('linear_decel', 0.3)
        need = self.v_max * max(self.v_max - self.v_entry, 0.0) / self.decel
        self.brake_dist = max(brake_dist, need)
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

        self.ekf = None
        self.ekf_rx = None
        self.last_tag_rx = None
        self.mode = 'INIT'          # INIT JOIN TRACK NO_TAGS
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
        self.get_logger().info(
            f'racetrack.2: lap {t.length:.2f} m, r {t.r:.3f} m | v_max {self.v_max} -> v_entry '
            f'{self.v_entry} over last {self.brake_dist:.2f} m -> v_exit {self.v_exit} '
            f'(curve w {self.v_entry / t.r:.2f} -> {self.v_exit / t.r:.2f} rad/s) | preview '
            f'entry {self.preview}s exit {self.preview_exit}s | latency {self.latency}s')
        if self.brake_dist > brake_dist + 1e-6:
            self.get_logger().warn(f'brake_dist raised {brake_dist:.2f} -> {self.brake_dist:.2f} m '
                                   f'to stay within linear_decel {self.decel}')
        self.create_timer(self.dt, self.tick)

    # ------------------------------------------------------------------ helpers

    def on_ekf(self, msg):
        p = msg.pose.pose
        self.ekf = (p.position.x, p.position.y, yaw_from_quat(p.orientation))
        self.ekf_rx = time.monotonic()

    def on_pose(self, msg):
        self.last_tag_rx = time.monotonic()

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
        if abs(e_head) > self.join_start:
            self.mode = 'JOIN'
        else:
            self.mode = 'TRACK'
            self.v = self.v_min
        self.get_logger().info(f'{why}: joining at s={self.s:.2f} m, off path {e_lat * 100:+.1f} cm, '
                               f'heading {D(e_head):+.1f} deg -> {self.mode}')

    # -------------------------------------------------------------------- loop

    def tick(self):
        now = time.monotonic()

        if self.mode == 'INIT':
            if (self.ekf is None or self.cmd_pub.get_subscription_count() == 0
                    or self.tag_age(now) > self.tag_fresh_sec):
                self.warn_every(now, 'init', 'waiting for EKF, fresh tags and a cmd_vel subscriber...')
                return
            self.join(now, 'start')
            return

        if now - self.ekf_rx > self.ekf_lost_sec:
            self.v = 0.0
            self.stop()
            self.warn_every(now, 'ekf', 'EKF stale, holding still')
            return

        tag_age = self.tag_age(now)
        if self.mode == 'NO_TAGS':
            self.stop()
            if tag_age < self.tag_fresh_sec:
                self.join(now, 'tags back')
            return
        if tag_age > self.tag_stop_sec:
            self.v = 0.0
            self.stop()
            self.get_logger().warn(f'no tags for {tag_age:.1f} s: stopping until they come back')
            self.mode = 'NO_TAGS'
            return

        x, y, yaw = self.pose(now)
        self.s = self.project(x, y, yaw, self.s)
        e_lat, e_head = self.errors(x, y, yaw)

        if self.mode == 'JOIN':
            if abs(e_head) > self.join_done:
                self.publish(0.0, -math.copysign(self.join_w, e_head))
                return
            self.mode = 'TRACK'
            self.v = self.v_min
            self.get_logger().info('on heading, tracking')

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

        # steering: entry looks ahead ff_preview_sec, inside the curve ff_preview_exit_sec
        in_curve = self.track.segment(self.s)[0] == 'curve'
        t_prev = self.preview_exit if in_curve else self.preview
        kappa = self.kappa_ff(self.s + self.v * t_prev)
        e_lat_c = clamp(e_lat, -self.lat_clamp, self.lat_clamp)
        e_head_c = clamp(e_head, -self.head_clamp, self.head_clamp)
        w = self.v * (kappa - self.k_heading * e_head_c - self.k_lateral * e_lat_c)
        self.publish(self.v, clamp(w, -self.w_limit, self.w_limit))

        self.update_lap(now, e_lat, e_head)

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


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = Racetrack()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.01)
    except KeyboardInterrupt:
        print('\n[Ctrl+C] stopping robot')
    finally:
        for _ in range(5):
            node.cmd_pub.publish(Twist())
            time.sleep(0.05)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
