#!/usr/bin/env python3
"""
trim_calibrate.py - measure left/right drift on a straight run and suggest TRIM_CONSTANT.

Put the robot on the mat in the middle of 4 tags, pointing along the long side (+x or -x),
with room ahead. Racetrack must be IDLE (or stopped). Then:

  python3 ./trim_calibrate.py --ros-args -p current_trim:=-0.04

1. Stands still settle_sec and averages /robot_pose_leveled -> start pose (any start, not 0,0).
2. Drives straight at power * v_max (75 % of MAX_RPM, no ramp, w = 0) until /odom says
   distance_m, or the mat edge / tag loss / timeout stops it. Joystick (twist_mux) overrides.
3. Stops, settles, averages the end pose.
4. In the start frame (u forward, e lateral, + = left) fits e = a + b*u + c*u^2 to the poses
   seen while driving (the first fit_skip_m skipped: start-up kick). Curvature k = 2c
   (+ = drifts left). Cross-check: end pose lateral offset and heading change.
5. Suggests a new trim two ways:
   - model:   trim_new = trim - trim_sign * k * base_width / 2
              (assumes right = v(1+trim), left = v(1-trim); trim_sign flips the convention)
   - history: every run is appended to ~/.ros/trim_calibration.yaml as (trim, k). Once there
              are runs with 2+ different trims, a straight-line fit k(trim) gives the trim
              where k = 0. That needs no model and no sign: after 2-3 runs trust this one.
"""

import math
import os
import time

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.srv import GetParameters
from rclpy.node import Node


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def mean_pose(samples):
    xs = [s[0] for s in samples]
    ys = [s[1] for s in samples]
    yaw = math.atan2(sum(math.sin(s[2]) for s in samples), sum(math.cos(s[2]) for s in samples))
    return float(np.mean(xs)), float(np.mean(ys)), yaw


class TrimCalibrate(Node):

    def __init__(self):
        super().__init__('trim_calibrate')

        def p(name, default):
            return self.declare_parameter(name, default).value

        self.power = p('power', 0.75)                       # fraction of v_max
        max_rpm = p('max_rpm', 140.0)                       # duckiebot.yaml MAX_RPM
        wheel_dia = p('wheel_dia', 0.0685)                  # duckiebot.yaml WHEEL_DIA
        self.base_width = p('base_width', 0.1)              # duckiebot.yaml BASE_WIDTH
        self.v = self.power * max_rpm / 60.0 * math.pi * wheel_dia
        self.distance = p('distance_m', 2.5)                # wanted run length (odom)
        self.settle = p('settle_sec', 2.0)
        self.fit_skip = p('fit_skip_m', 0.15)
        self.timeout = p('timeout_sec', 15.0)
        self.tag_lost = p('tag_lost_sec', 1.0)              # stop if no pose this long while driving
        self.trim = p('current_trim', float('nan'))         # nan -> read TRIM_CONSTANT from the driver
        self.trim_sign = p('trim_sign', 1.0)                # +1: + trim makes it turn left
        self.driver = p('driver_node', '/rosrider_node')
        self.history_file = os.path.expanduser(p('history_file', '~/.ros/trim_calibration.yaml'))
        # mat: 16 rows x 4 cols, 0.25 m, tags x 0..3.75, y 0..-0.75; keep this far inside
        self.x_min, self.x_max = p('mat_x_min', 0.0), p('mat_x_max', 3.75)
        self.y_min, self.y_max = p('mat_y_min', -0.75), p('mat_y_max', 0.0)
        self.margin = p('edge_margin_m', 0.15)
        cmd_topic = p('cmd_topic', '/cmd_vel_stack')        # through twist_mux; /cmd_vel without it

        self.cmd_pub = self.create_publisher(Twist, cmd_topic, 10)
        self.create_subscription(PoseWithCovarianceStamped, p('pose_topic', '/robot_pose_leveled'),
                                 self.on_pose, 20)
        self.create_subscription(Odometry, p('odom_topic', '/odom'), self.on_odom, 20)

        self.pose = None
        self.pose_rx = None
        self.odom_xy = None
        self.mode = 'WAIT'
        self.t_mode = time.monotonic()
        self.start_samples = []
        self.end_samples = []
        self.run = []               # (u, e, odom distance) while driving
        self.start = None
        self.run_len = 0.0
        self.odom0 = None
        self.stop_reason = ''
        self.done = False
        self.last_wait_log = 0.0

        self.param_future = None
        if math.isnan(self.trim):
            self.param_client = self.create_client(GetParameters, self.driver + '/get_parameters')

        self.get_logger().info(f'trim calibration: {self.power * 100:.0f} % = {self.v:.3f} m/s, '
                               f'up to {self.distance} m, commands on {cmd_topic}')
        self.create_timer(0.05, self.tick)

    # ------------------------------------------------------------------ inputs

    def on_pose(self, msg):
        p = msg.pose.pose
        self.pose = (p.position.x, p.position.y, yaw_from_quat(p.orientation))
        self.pose_rx = time.monotonic()
        if self.mode == 'SETTLE_START':
            self.start_samples.append(self.pose)
        elif self.mode == 'SETTLE_END':
            self.end_samples.append(self.pose)
        elif self.mode == 'RUN' and self.start is not None:
            u, e = self.to_start_frame(self.pose)
            self.run.append((u, e, self.odom_dist()))

    def on_odom(self, msg):
        self.odom_xy = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    def odom_dist(self):
        if self.odom0 is None or self.odom_xy is None:
            return 0.0
        return math.hypot(self.odom_xy[0] - self.odom0[0], self.odom_xy[1] - self.odom0[1])

    def to_start_frame(self, pose):
        x0, y0, h0 = self.start
        dx, dy = pose[0] - x0, pose[1] - y0
        return dx * math.cos(h0) + dy * math.sin(h0), -dx * math.sin(h0) + dy * math.cos(h0)

    def send(self, v):
        cmd = Twist()
        cmd.linear.x = v
        self.cmd_pub.publish(cmd)

    def set_mode(self, mode):
        self.mode = mode
        self.t_mode = time.monotonic()

    # -------------------------------------------------------------------- loop

    def tick(self):
        now = time.monotonic()
        dt = now - self.t_mode

        if self.mode == 'WAIT':
            missing = []
            if self.pose_rx is None or now - self.pose_rx > 0.5:
                missing.append('tag pose')
            if self.odom_xy is None:
                missing.append('odom')
            if self.cmd_pub.get_subscription_count() == 0:
                missing.append('a subscriber on the cmd topic')
            if math.isnan(self.trim):
                self.read_trim()
                missing.append(f'TRIM_CONSTANT from {self.driver} (or -p current_trim:=...)')
            if missing:
                if now - self.last_wait_log > 2.0:
                    self.last_wait_log = now
                    self.get_logger().warn('waiting for: ' + ', '.join(missing))
                return
            self.get_logger().info(f'current trim {self.trim:+.4f}; standing still {self.settle} s')
            self.set_mode('SETTLE_START')

        elif self.mode == 'SETTLE_START':
            if dt < self.settle:
                return
            if len(self.start_samples) < 5:
                return self.finish(f'only {len(self.start_samples)} tag poses while standing still')
            self.start = mean_pose(self.start_samples)
            x0, y0, h0 = self.start
            room = self.room_ahead(x0, y0, h0)
            self.run_len = min(self.distance, room)
            self.get_logger().info(f'start x {x0:.3f} y {y0:.3f} heading {math.degrees(h0):+.1f} deg '
                                   f'({len(self.start_samples)} poses) | room ahead {room:.2f} m, '
                                   f'driving {self.run_len:.2f} m')
            if self.run_len < 1.0:
                return self.finish('less than 1 m of mat ahead: turn it to face the long side')
            self.odom0 = self.odom_xy
            self.set_mode('RUN')

        elif self.mode == 'RUN':
            d = self.odom_dist()
            x, y, _ = self.pose
            why = None
            if d >= self.run_len:
                why = f'distance {d:.2f} m reached'
            elif now - self.pose_rx > self.tag_lost:
                why = f'no tag pose for {now - self.pose_rx:.1f} s'
            elif not (self.x_min + 0.05 < x < self.x_max - 0.05 and self.y_min - 0.05 < y < self.y_max + 0.05):
                why = f'mat edge (x {x:.2f} y {y:.2f})'
            elif dt > self.timeout:
                why = 'timeout'
            if why:
                self.stop_reason = why
                self.send(0.0)
                self.get_logger().info(f'stop: {why}')
                self.set_mode('STOP')
                return
            self.send(self.v)                       # constant, no ramp, w = 0

        elif self.mode == 'STOP':
            self.send(0.0)
            if dt > 1.0:
                self.set_mode('SETTLE_END')

        elif self.mode == 'SETTLE_END':
            if dt < self.settle:
                return
            self.report()
            self.finish(None)

    def room_ahead(self, x, y, h):
        """Distance along heading h until the mat edge minus margin."""
        dists = []
        c, s = math.cos(h), math.sin(h)
        if c > 1e-3:
            dists.append((self.x_max - self.margin - x) / c)
        if c < -1e-3:
            dists.append((self.x_min + self.margin - x) / c)
        if s > 1e-3:
            dists.append((self.y_max + 0.05 - y) / s)
        if s < -1e-3:
            dists.append((self.y_min - 0.05 - y) / s)
        return max(0.0, min(dists)) if dists else 0.0

    def read_trim(self):
        if self.param_future is None:
            if not self.param_client.service_is_ready():
                return
            req = GetParameters.Request()
            req.names = ['TRIM_CONSTANT']
            self.param_future = self.param_client.call_async(req)
            return
        if not self.param_future.done():
            return
        res = self.param_future.result()
        self.param_future = None
        if res is not None and res.values and res.values[0].type == 3:     # PARAMETER_DOUBLE
            self.trim = res.values[0].double_value

    # ------------------------------------------------------------------ result

    def report(self):
        log = self.get_logger()
        pts = [(u, e) for u, e, _ in self.run if u >= self.fit_skip]
        if len(pts) < 8:
            log.error(f'only {len(pts)} tag poses while driving: no fit (camera blur? drive slower)')
            return
        u = np.array([q[0] for q in pts])
        e = np.array([q[1] for q in pts])
        c2, c1, c0 = np.polyfit(u, e, 2)
        k_fit = 2.0 * c2                                        # 1/m, + = drifts left
        resid = float(np.sqrt(np.mean((np.polyval([c2, c1, c0], u) - e) ** 2)))

        k_end = float('nan')
        e_end = float('nan')
        dpsi = float('nan')
        d_end = float('nan')
        if len(self.end_samples) >= 5:
            end = mean_pose(self.end_samples)
            d_end, e_end = self.to_start_frame(end)
            dpsi = wrap(end[2] - self.start[2])
            k_end = dpsi / max(d_end, 1e-3)

        dtrim = -self.trim_sign * k_fit * self.base_width / 2.0
        trim_model = self.trim + dtrim
        radius = abs(1.0 / k_fit) if abs(k_fit) > 1e-6 else float('inf')
        side = 'LEFT' if k_fit > 0 else 'RIGHT'

        log.info('------------------------------------------------------------')
        log.info(f'run: {u.max():.2f} m, {len(pts)} poses, stop: {self.stop_reason}')
        log.info(f'drift: curves {side}, k {k_fit:+.4f} 1/m (radius {radius:.1f} m), '
                 f'{100 * k_fit / 2:+.1f} cm sideways per m^2, fit rms {100 * resid:.1f} cm')
        if not math.isnan(k_end):
            log.info(f'end pose: {d_end:.2f} m ahead, {100 * e_end:+.1f} cm lateral (+ = left), '
                     f'heading {math.degrees(dpsi):+.1f} deg -> k {k_end:+.4f} 1/m '
                     f'(includes the start-up kick)')
        log.info(f'model:   trim {self.trim:+.4f} -> {trim_model:+.4f}  '
                 f'(assumes + trim turns left; if the next run drifts MORE, use -p trim_sign:=-1)')

        hist = self.save_history(k_fit, e_end, dpsi)
        trims = np.array([h['trim'] for h in hist])
        ks = np.array([h['k'] for h in hist])
        if len(set(np.round(trims, 5))) >= 2:
            b, a = np.polyfit(trims, ks, 1)                  # k = a + b * trim
            if abs(b) > 1e-6:
                log.info(f'history: {len(hist)} runs, k = {a:+.4f} {b:+.3f}*trim -> '
                         f'k = 0 at trim {-a / b:+.4f}   <- use this one')
        else:
            log.info(f'history: {len(hist)} run(s) at one trim value: set the model value, '
                     f'run again, then the history fit appears')
        log.info('------------------------------------------------------------')

    def save_history(self, k, e_end, dpsi):
        hist = []
        try:
            with open(self.history_file) as f:
                hist = yaml.safe_load(f) or []
        except FileNotFoundError:
            pass
        except Exception as ex:                                   # noqa: BLE001
            self.get_logger().warn(f'could not read {self.history_file}: {ex}')
        hist.append({'time': time.strftime('%Y-%m-%d %H:%M:%S'), 'trim': float(self.trim),
                     'k': float(k), 'v': float(self.v),
                     'end_lateral_m': None if math.isnan(e_end) else float(e_end),
                     'heading_change_deg': None if math.isnan(dpsi) else float(math.degrees(dpsi))})
        try:
            os.makedirs(os.path.dirname(self.history_file), exist_ok=True)
            with open(self.history_file, 'w') as f:
                yaml.safe_dump(hist, f, sort_keys=False)
        except Exception as ex:                                   # noqa: BLE001
            self.get_logger().warn(f'could not write {self.history_file}: {ex}')
        return [h for h in hist if abs(h.get('v', self.v) - self.v) < 0.02]   # same speed only

    def finish(self, error):
        self.send(0.0)
        if error:
            self.get_logger().error(error)
        self.done = True


def main():
    rclpy.init()
    node = TrimCalibrate()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    finally:
        for _ in range(5):                                          # make sure it stops
            node.send(0.0)
            time.sleep(0.02)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
