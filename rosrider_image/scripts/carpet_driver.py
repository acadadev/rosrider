#!/usr/bin/env python3
'''
Copyright (c) 2026 Acada Robotics and Can Altineller

carpet_driver.py - localize on an AprilTag floor and drive its loop: the carpet's two
lanes (floor_21x11_track.yaml) or the mat's one (mat_16x4_stadium.yaml).

Everything comes from the track file (rosrider_image/floor/): lanes, stop lines, zones
and parking spots, in metres in the floor's frame (map). The carpet's track comes from
make_floor.py --track; the mat's is written by hand, one lane with the dock on it and
no spur, junction, stop lines or zones (what a track leaves out, the driver does
without: no second lane, no reverse; no junction, no junction rule). No image
processing: the robot's pose is carpet_localization's /carpet_pose (from the apriltag
detections only), carried between tag fixes by the wheel odometry on /odom: the Fusion
class of carpet_fusion.py. Idle, it only localizes: drive with the joystick and watch.

With imu_topic set (launch: imu:=true, /imu/data) the odometry between fixes is the
wheels' distance along the IMU's heading (GyroOdom, carpet_fusion.py): the wheels count
turns wrong (BASE_WIDTH, scrub on the mat), the gyro does not, and the turn rate the
pose is pushed on by is the gyro's. imu_yaw: orientation (the change in the IMU
filter's yaw, default) or gyro (its rate, integrated). No IMU data for imu_timeout_sec:
the wheels' heading, logged, until it comes back. Unchanged either way: the
calibrations measure the wheels' own odometry, and map -> odom is to rosrider_node's
odom frame (the wheels'). Default: imu_topic '' (the wheels alone, as before).

Two checks before setting off (start, dock and calibrate from IDLE), each logged:
  gyro    with imu_topic: standing, the IMU must not show a turn of more than
          gyro_still_max_dps (2 deg/s; 0 = no check). Its zero can be taken while the robot
          is being moved (2026-12-25: 17 deg/s at rest, and the robot left the carpet). It
          needs about 1.5 s of standing still; no IMU data is no reason to refuse, the
          wheels' heading is used then. Checked only before setting off, not on the way.
  motors  the board must not hold the motors off: battery low or too high, a fuse, a fault
          (power_status and system_status on diagnostics_topic, /rosrider/diagnostics,
          from rosrider_node; no message yet, as in the simulation, or '': no check). The
          same on the way: the driver goes IDLE and waits for a new start, else the robot
          would set off by itself when a low battery recovers a little with the motors off.

Carpet lanes (right-hand traffic): clockwise = inner lane, counterclockwise = outer lane.

  boot    parked on dock spot start_spot, nose north (to the spur): until the first tag
          fix that is taken as the pose
  start   at a parking spot (within spot_radius_m of its centre): leave the dock
            forward (north) one cell, turn on the spot towards the spur (right from the
            spots west of it, left from those east), drive to the spur's exit lane,
            turn north on the spot, up the spur to its stop line, stop, then join
            the loop: clockwise on the inner lane (right turn), or with reverse:=true
            counterclockwise on the outer lane (left turn), keep going round
          anywhere else near the loop: join the lane that runs the way the robot
            faces (clockwise -> inner, counterclockwise -> outer)
  on the loop: stop at the lane's stop line before the junction for stop_sec, go on.
  The blue speed traps are not used.
  A dock spot on a lane (the mat's, a spot with lane and s): the robot is parked on the
  lane facing along it (the spot's yaw_deg); start drives on round from there, dock
  drives round to it and stops on it. A spot beside its lane (lane, leave_s and join_s,
  the stadium route's): dock stops on the lane at leave_s, drives straight onto the spot
  and turns to its yaw_deg; start drives straight from it onto the lane at join_s.

Steering on a path: curvature feed-forward + heading and lateral feedback,
    w = v * (kappa(s + v * ff_preview_sec) - k_heading * e_heading - k_lateral * e_lateral)
kappa is the track's curvature averaged over ff_avg_sec of travel round that point: a
line meets an arc with a step in curvature (the mat's corners: 0 -> 8 1/m), and taken at
one point the step goes into w whole, the robot turning in jerks; averaged it is a ramp
of ff_avg_sec. 0 = one point.
Speed: the speed preset's v_max, but never more than the wheels can drive: in a curve of
curvature k the outer wheel runs at v (1 + |k| b / 2) (b = wheel_base_m), and it must stay
under wheel_speed_max (the board's MAX_RPM, less a margin) with corner_headroom of extra
turn left for the feedback. So the driver brakes at linear_decel ahead of curves too
(looking corner_lookahead_m ahead), takes them at that speed in one smooth arc, and speeds
up after (the carpet's r 0.125 m corners: about 0.29 m/s). And every command (v, w) that
would still put a wheel over wheel_speed_max is scaled down whole, keeping its curvature,
rather than the board clipping one wheel and bending the path. Braking at linear_decel
also ahead of stop lines and path ends. Turns on the spot: P on yaw,
at least pivot_w_min, steered on the heading pivot_lead_sec ahead (the turn coasts on
after w = 0), then standing within pivot_tol for pivot_settle_sec while the tag fixes
pull the pose in (fix_alpha_still), turning again if they pull it out.

Commands (std_msgs/String on /card/command, e.g. from card_commander.py):
    start / stop (brake, then IDLE) / estop (zero at once, then IDLE)
    calibrate_trim        to dock spot calibrate_spot, facing as parked there (north on
                          the carpet, east on the mat); then calibrate_runs straight runs
                          that way at calibrate_speed with w = 0 (open loop): up the spur
                          to the top road on the carpet, along the top lane on the mat,
                          each fitted (curvature, heading, odometry vs tags); back to the
                          spot after each. A run stops early if, braking from there, it
                          would come within calibrate_edge_margin_m of the floor's edge.
                          Then it sets the trim on the board: rosrider_node's
                          TRIM_CONSTANT += the runs' mean trim change, at most trim_max_step
                          (+ curves right: the firmware takes the left wheel's target
                          x (1 + trim), the right's x (1 - trim); rosrider_doc says the
                          opposite, and is wrong; tested on duckiebot 2026-12-17),
                          read and set with its parameter service (parameter rosrider_node,
                          the node's name). For this session only: rosrider_node starts from
                          param/duckiebot.yaml again; the log says the value to put there.
                          The motors' pull is not the same every run: run it again to see
                          the curvature shrink (it grows if the sign were the other way).
                          Both calibrations first read BASE_WIDTH from rosrider_node (there
                          is no copy here): no rosrider_node (the simulation, where the
                          wheel separation is exact anyway) or no answer in 3 s, no
                          calibration.
    calibrate_spin        to the same spot, facing as parked; then turns on the spot,
                          calibrate_spin_turns counterclockwise, then as many clockwise, at
                          calibrate_spin_w. Odometry's turn against the tags' over the same
                          stretch gives the effective wheel separation:
                              base_width_effective_m = BASE_WIDTH x odometry's turn / tags'
                          the BASE_WIDTH that makes odometry's turns right. It is not the
                          tape measure's: it takes in the wheel size's error (odometry's
                          distance off by a factor, calibrate_trim's odom_scale, puts its
                          turns off by the same) and the wheels scrubbing as they turn on
                          the spot. On the duckiebot (2026-12-12): 0.115-0.118 against
                          ~0.104 measured, the wheels wobbling on their axles.
                          Odometry's turn is its own continuous count, the tags' unwrapped
                          against it, so stretches with no tag in view lose nothing; each
                          direction reports the largest such gap. The two directions should
                          agree within a few mm.
                          Not set by itself: the operator tries it on the robot, standing:
                              ros2 param set /rosrider_node BASE_WIDTH 0.115
                          rosrider_node takes it at once, in odometry and in its turns (and
                          passes it to the board, which only stores it), so the next spin
                          reads it and should report about it. To keep it: BASE_WIDTH in
                          rosrider_node's param/duckiebot.yaml (a param set lasts the session).
  Results: each goes to the log, to carpet/calibration (latched), and is appended to its
  routine's history file, calibrate_history with {kind} = trim or spin: on the robot (user
  can) /home/can/.ros/calibrate_trim.yaml and calibrate_spin.yaml; the trim set on the board
  is appended to the trim file too. Then the robot is on calibrate_spot again, facing as
  parked, idle. Nothing else is changed: WHEEL_DIA stays (the driver's speeds and the
  carpet's distances go by it), the urdf is not touched.
    reverse               switch lanes and so direction: brake, turn to face the other
                          lane, across, turn to its direction, go on round (two lanes only)
    dock / dock_N         park on spot N (default start_spot). Carpet: leave the loop at
                          the junction, nose north: the next time round, after the stop
                          line, turn into the spur, down to the dock, onto the spot. Mat:
                          drive on round to the spot on the lane, stop there, turn to
                          the spot's heading (out of the corner it may be a little off).
    speed_slow / speed_normal / speed_fast
  In IDLE nothing is published on cmd_vel (after a few zeros), so the joystick can drive.
  State (latched) on /program/state, the zone the robot is in (latched) on /carpet/zone,
  the fused pose on /carpet/fused_pose; map -> odom on /tf.

  Gap keeping (fleet): never closer than gap_m behind a peer on our path ahead.

  Junction and dock corridor rule (fleet, param peers = the other robots' namespaces,
  comma separated): one robot at a time in the junction box, and in the dock's corridor
  (the row in front of the spots). On carpet/junction and carpet/corridor a robot
  announces wait <t>, then go <t> once no peer is in the box (its fused pose), going in or
  waiting longer, and free once out of it again. The junction is waited for at the stop
  lines (after stop_sec); the corridor before leaving a spot, and on the way in, one cell
  up the spur from it. Without peers nothing changes.

  All topic names are relative: /card/command etc. on a robot without a namespace, and
  /<robot>/card/command etc. in a fleet (world_april_fleet.launch.py), where the frames
  are <robot>/odom, <robot>/base_footprint and the carpet frame map is shared.

  ros2 topic pub --once /card/command std_msgs/msg/String "{data: start}"
  ros2 topic pub --once /card/command std_msgs/msg/String "{data: dock_3}"
  ros2 topic pub --once /card/command std_msgs/msg/String "{data: dock}"
'''
import collections
import datetime
import math
import os

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from nav_msgs.msg import Path as PathMsg
from rcl_interfaces.msg import SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from rosrider_interfaces.msg import Diagnostics
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster

from carpet_fusion import Fusion, GyroCheck, GyroOdom, compose, hist_at, inverse, map_odom_tf, wrap, yaw_of   # same dir
from events_executor import executor_for

# the status bits with which the board holds the motors off (rosrider_interfaces README; the
# firmware's motors_disabled). Not CMD_TIMEOUT, power 0x80: always set while nothing drives
POWER_OFF = {0x02: 'battery low', 0x04: 'battery voltage too high', 0x08: 'main fuse',
             0x10: 'left motor fuse', 0x20: 'right motor fuse', 0x40: 'power bad'}
SYSTEM_OFF = {0x80: 'EEPROM error', 0x40: 'board needs a restart', 0x20: 'battery empty, powering off',
              0x04: 'no battery reading, board reset needed', 0x02: 'a board parameter was refused'}


def motors_off(power, system):
    '''Why the board holds the motors off, or None.'''
    why = ([n for bit, n in POWER_OFF.items() if power & bit] +
           [n for bit, n in SYSTEM_OFF.items() if system & bit])
    return ', '.join(why) or None


def spin_turned(fix_t, fix_yaw, odo_t, odo_cum):
    '''How far the robot turned between the first and the last tag fix, by the tags and by
    odometry (rad), and the tags' yaw unwrapped. Odometry's turn comes from its own unwrapped
    yaw (odo_cum, summed at every odometry message), interpolated to the fix times. The tags'
    yaw is unwrapped against it: their difference changes little from one fix to the next
    however long the gap, where the yaw itself can turn more than half a turn between two fixes
    (no tag in view), which unwrapping on its own takes for a turn the other way.'''
    oy = np.interp(fix_t, odo_t, odo_cum)
    d = np.empty(len(fix_t))
    d[0] = wrap(fix_yaw[0] - oy[0])
    for i in range(1, len(fix_t)):
        d[i] = d[i - 1] + wrap(fix_yaw[i] - oy[i] - d[i - 1])
    ty = oy + d
    return float(ty[-1] - ty[0]), float(oy[-1] - oy[0]), ty


def line(a, b):
    return {'type': 'line', 'start': [float(a[0]), float(a[1])], 'end': [float(b[0]), float(b[1])]}


def turn(p, heading, radius, angle):
    '''Arc from p, heading (rad), turning angle (rad, + = left) on radius.'''
    side = 1.0 if angle > 0 else -1.0
    c = np.array(p) + radius * side * np.array([-math.sin(heading), math.cos(heading)])
    a0 = math.atan2(p[1] - c[1], p[0] - c[0])
    end = c + radius * np.array([math.cos(a0 + angle), math.sin(a0 + angle)])
    return ({'type': 'arc', 'centre': c.tolist(), 'radius': radius,
             'start_deg': math.degrees(a0), 'sweep_deg': math.degrees(angle)}, end)


def seg_points(g, t):
    '''Points of a segment at fractions t: (xy, yaw, kappa, length).'''
    if g['type'] == 'line':
        a, b = np.array(g['start'], float), np.array(g['end'], float)
        return (a + t[:, None] * (b - a), np.full(len(t), math.atan2(*(b - a)[::-1])),
                np.zeros(len(t)), float(np.linalg.norm(b - a)))
    C, r = np.array(g['centre'], float), float(g['radius'])
    a0, sw = math.radians(g['start_deg']), math.radians(g['sweep_deg'])
    th = a0 + t * sw
    return (C + r * np.c_[np.cos(th), np.sin(th)], th + math.copysign(math.pi / 2, sw),
            np.full(len(t), math.copysign(1.0 / r, sw)), abs(sw) * r)


class Path:
    '''Segments (track file format) sampled every ds: s, x, y, yaw, kappa.'''

    def __init__(self, segs, cyclic, ds=0.005):
        s, xy, yaw, k = [], [], [], []
        s0 = 0.0
        for g in segs:
            L = seg_points(g, np.zeros(1))[3]
            n = max(1, math.ceil(L / ds))
            t = np.arange(n) / n
            pts, h, kk, _ = seg_points(g, t)
            s.append(s0 + t * L)
            xy.append(pts)
            yaw.append(h)
            k.append(kk)
            s0 += L
        if not cyclic:                                   # and the end point
            pts, h, kk, _ = seg_points(segs[-1], np.ones(1))
            s.append([s0])
            xy.append(pts)
            yaw.append(h)
            k.append(kk)
        xy = np.vstack(xy)
        self.s, self.x, self.y = np.concatenate(s), xy[:, 0], xy[:, 1]
        self.yaw, self.k = np.concatenate(yaw), np.concatenate(k)
        self.length, self.cyclic, self.ds = s0, cyclic, ds
        # integral of the curvature from s 0 at each sample, for k_mean
        nxt = np.append(self.s[1:], s0 if cyclic else self.s[-1])
        self.K = np.concatenate([[0.0], np.cumsum(self.k * (nxt - self.s))])

    def k_int(self, s):
        '''Integral of the curvature from s 0 to s (round and round on a cyclic path).'''
        n = 0
        if self.cyclic:
            n, s = divmod(s, self.length)
        else:
            s = min(max(s, 0.0), self.s[-1])
        i = self.index(s)
        return n * self.K[-1] + self.K[i] + self.k[i] * (s - self.s[i])

    def k_mean(self, s, span):
        '''Curvature averaged over span metres round s (at s itself when span is 0).'''
        if span <= self.ds:
            return float(self.k[self.index(s)])
        return float((self.k_int(s + span / 2) - self.k_int(s - span / 2)) / span)

    def index(self, s):
        if self.cyclic:
            s %= self.length
        return int(min(max(np.searchsorted(self.s, s, side='right') - 1, 0), len(self.s) - 1))

    def nearest(self, x, y, hint=None, window=0.4):
        if hint is None:
            idx = np.arange(len(self.s))
        else:
            w = int(window / self.ds)
            idx = np.arange(hint - w, hint + w + 1)
            idx = idx % len(self.s) if self.cyclic else idx[(idx >= 0) & (idx < len(self.s))]
        d = (self.x[idx] - x) ** 2 + (self.y[idx] - y) ** 2
        i = int(idx[np.argmin(d)])
        return i, math.sqrt(float(d.min()))


class Leg:
    def __init__(self, kind, name, path=None, yaw=None, s_start=0.0, stops=(), through=False):
        self.kind, self.name, self.path, self.yaw = kind, name, path, yaw
        self.s_start, self.stops = s_start, list(stops)   # stops: s on the path
        self.through = through          # path leg: run on into the next leg, no stop at the end
        self.exit_s = None              # lane leg: leave the lane here (unwrapped s), at speed
        self.park_s = None              # lane leg: stop here (unwrapped s), the route's end


class ZoneLock:
    '''One robot at a time in a box on the carpet, agreed among the peers. On
    carpet/<name> (latched) each robot says free, wait <t> (waiting to go in since t) or
    go <t> (going in / in it since t). A robot may go in when no peer is in the box (by
    its fused pose), going in, or waiting longer; it is free again once out of the box.'''

    def __init__(self, node, name, box, latched):
        self.node, self.name, self.box = node, name, box
        self.state, self.t, self.inside = 'free', 0.0, False
        self.peer = {}
        self.pub = node.create_publisher(String, f'carpet/{name}', latched)
        for peer in node.peers:
            node.create_subscription(
                String, f'/{peer}/carpet/{name}',
                lambda m, peer=peer: self.peer.__setitem__(peer, m.data.split()), latched)
        self.set('free')

    def contains(self, x, y, margin=0.0):
        x0, y0, x1, y1 = self.box
        return x0 - margin <= x <= x1 + margin and y0 - margin <= y <= y1 + margin

    def set(self, state, t=0.0):
        self.state, self.t = state, t
        if state == 'go':
            self.inside = False
        self.pub.publish(String(data=state if state == 'free' else f'{state} {t:.3f}'))

    def blocker(self):
        '''Why we may not go in yet, or None.'''
        node = self.node
        now = node.now()
        for peer in node.peers:
            pp = node.peer_pose.get(peer)
            if pp is not None and now - pp[2] < 1.0 and self.contains(pp[0], pp[1], node.j_margin):
                return f'{peer} is in it'
            st = self.peer.get(peer, ['free'])
            if st[0] == 'go' and now - float(st[1]) < node.j_go_timeout:
                return f'{peer} is going in'
            if st[0] == 'wait' and (float(st[1]), peer) < (self.t, node.me):
                return f'{peer} was first'
        return None

    def update(self, pose):
        '''Going in: free once out of the box again (or if we never got into it).'''
        if self.state != 'go':
            return
        if self.contains(pose[0], pose[1], self.node.j_margin):
            self.inside = True
        elif self.inside or self.node.now() - self.t > self.node.j_go_timeout:
            self.set('free')


class CarpetDriver(Node):

    def __init__(self):
        super().__init__('carpet_driver')
        p = lambda n, v: self.declare_parameter(n, v).value   # noqa: E731
        track_file = p('track_file', '')
        self.reverse_start = p('reverse', False)         # start counterclockwise (outer lane)
        # where the robot is parked at boot: used as its pose if 'start' comes before any
        # tag fix (from a spot the camera sees no whole tag); -1 = always wait for a fix
        self.start_spot = p('start_spot', 1)
        self.start_yaw = math.radians(p('start_yaw_deg', 90.0))    # parked nose north (spots without yaw_deg)
        self.spot_radius = p('spot_radius_m', 0.12)
        self.join_radius = p('join_radius_m', 0.6)       # max distance to a lane to join it
        self.stop_sec = p('stop_sec', 2.0)
        self.stop_offset = p('stop_offset_m', 0.10)      # base_footprint stops this far before a line
        self.speed_names = list(p('speed_names', ['slow', 'normal', 'fast']))
        self.speed_v_max = list(p('speed_v_max', [0.12, 0.20, 0.30]))
        self.speed_name = p('speed', 'normal')
        self.accel = p('linear_accel', 0.4)
        self.decel = p('linear_decel', 0.5)
        self.w_max = p('w_max', 3.0)                     # driving: the mat's r 0.125 m turns at 0.3 m/s take 2.4
        self.pivot_w_max = p('pivot_w_max', 1.5)         # turning on the spot
        self.wheel_v_max = p('wheel_speed_max', 0.45)    # m/s; duckiebot's MAX_RPM 140 = 0.50
        self.wheel_b = p('wheel_base_m', 0.111)          # the wheels' spacing (BASE_WIDTH)
        self.corner_headroom = p('corner_headroom', 0.2)  # curves: this much more turn kept for feedback
        self.corner_look = p('corner_lookahead_m', 0.4)  # curves this far ahead slow us down
        self.k_heading = p('k_heading', 6.0)
        self.k_lateral = p('k_lateral', 25.0)
        self.ff_preview = p('ff_preview_sec', 0.3)
        self.ff_avg = p('ff_avg_sec', 0.3)               # curvature averaged over this much travel
        self.pivot_kp = p('pivot_kp', 2.5)
        self.pivot_w_min = p('pivot_w_min', 0.25)
        self.pivot_tol = math.radians(p('pivot_tol_deg', 1.5))
        self.pivot_settle = p('pivot_settle_sec', 0.5)   # within pivot_tol, standing, this long
        self.pivot_lead = p('pivot_lead_sec', 0.3)       # the turn coasts on this long after w = 0
        self.dock_next = None                            # dock on this spot once on the lane
        self.odom_v, self.odom_w = 0.0, 0.0              # speed (wheels), turn rate (gyro, else wheels)
        # imu_topic: the fused pose runs on the wheels' distance and the IMU's heading
        # (GyroOdom); '' = the wheels alone, as before. The calibrations and map -> odom
        # always go by the wheels' own odometry (wheel_hist).
        self.imu_topic = p('imu_topic', '')
        self.imu_yaw = p('imu_yaw', 'orientation')       # orientation (the IMU's filter) or gyro
        self.gyro = GyroOdom(p('imu_timeout_sec', 0.5)) if self.imu_topic else None
        self.gyro_stale = True                           # for the log: when it changes
        self.gyro_check = GyroCheck()
        self.gyro_max = p('gyro_still_max_dps', 2.0)     # standing, deg/s; more: no start. 0 = no check
        self.gyro_was_bad = False                        # for the log: when it changes
        self.board_off = None                            # why the board holds the motors off
        # (t, (x, y, yaw)) /odom as it came; long enough for a whole trim run (the mat's top
        # lane at calibrate_speed: about 16 s), 37 s at UPDATE_RATE 32
        self.wheel_hist = collections.deque(maxlen=1200)
        self.fix_alpha = p('fix_alpha', 0.5)             # how far each tag fix pulls the pose
        # ... and standing still (the wheels' odometry): the tags in view do not change, so
        # the fixes do not jump; a pivot's end (pivot_settle_sec) then settles on them
        self.fix_alpha_still = p('fix_alpha_still', 0.5)
        self.fix_reject = p('fix_reject_m', 0.3)         # fixes this far off are outliers ...
        self.fix_reject_max = p('fix_reject_max', 5)     # ... unless this many come in a row
        self.lost_sec = p('lost_sec', 5.0)               # no tag fix while driving: stop
        self.hz = p('control_hz', 20.0)
        # calibrate: open-loop straight runs from a dock spot, the way it faces; output only
        self.cal_spot = p('calibrate_spot', 5)
        self.cal_runs = p('calibrate_runs', 3)
        self.cal_v = p('calibrate_speed', 0.2)            # m/s, w = 0
        self.cal_settle = p('calibrate_settle_sec', 2.0)
        self.cal_end_y = p('calibrate_end_y', -0.30)      # stop the run here (carpet y, m)
        self.cal_max_dist = p('calibrate_max_dist_m', 1.5)
        self.cal_max_lateral = p('calibrate_max_lateral_m', 0.7)
        self.cal_tag_lost = p('calibrate_tag_lost_sec', 1.0)
        self.cal_edge = p('calibrate_edge_margin_m', 0.15)  # a run stops before the floor's edge
        self.cal_fit_skip = p('calibrate_fit_skip_m', 0.15)  # start-up kick, not fitted
        self.cal_history = p('calibrate_history', '~/.ros/calibrate_{kind}.yaml')   # one per routine
        # the calibrations read BASE_WIDTH from rosrider_node as they start (there is no copy
        # here); calibrate_trim then sets the trim on the board (its TRIM_CONSTANT) for this
        # session: the runs' mean change, at most trim_max_step at a time
        self.trim_node = p('rosrider_node', 'rosrider_node')
        self.trim_max_step = p('trim_max_step', 0.01)
        self.trim_client = AsyncParameterClient(self, self.trim_node)
        self.base_width = None                            # m, rosrider_node's, read per calibration
        self.bw_asked = None                              # calibration waiting for BASE_WIDTH
        self.spin_turns = p('calibrate_spin_turns', 3)       # each way
        self.spin_w = p('calibrate_spin_w', 0.5)              # rad/s
        self.spin_alpha = p('calibrate_spin_accel', 1.0)      # rad/s^2
        self.cal_kind = 'trim'
        self.cal_pending, self.cal, self.cal_deferred = False, None, False
        cmd_topic = p('cmd_topic', 'cmd_vel_stack')
        start_enabled = p('start_enabled', False)

        if not track_file:
            from ament_index_python.packages import get_package_share_directory
            track_file = (get_package_share_directory('rosrider_image') +
                          '/floor/floor_21x11_track.yaml')
        with open(track_file) as f:
            self.track = yaml.safe_load(f)
        self.pitch = self.track['carpet']['pitch']
        self.lanes = {n: Path(v['segments'], cyclic=True) for n, v in self.track['lanes'].items()}
        self.lane_stops = {n: [ln['s'] for ln in self.track.get('lines', [])
                               if ln['kind'] == 'stop' and ln['lane'] == n] for n in self.lanes}

        # pose: map (carpet) <- odom correction from tag fixes, odom from the wheels; the
        # same fusion as carpet_fusion.py, pushed on by our own command
        self.fusion = Fusion(self.fix_alpha, self.fix_reject, self.fix_reject_max)
        self.last_fix = None
        self.cmd = (0.0, 0.0)

        self.state, self.legs, self.leg = 'IDLE', [], None
        self.zeros_left = 0
        self.zone = None

        self.cmd_pub = self.create_publisher(Twist, cmd_topic, 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state_pub = self.create_publisher(String, p('state_topic', 'program/state'), latched)
        self.zone_pub = self.create_publisher(String, 'carpet/zone', latched)
        self.cal_pub = self.create_publisher(String, 'carpet/calibration', latched)
        self.pose_pub = self.create_publisher(PoseStamped, 'carpet/fused_pose', 10)
        self.route_pub = self.create_publisher(PathMsg, 'carpet/route', latched)
        lane_pubs = {n: self.create_publisher(PathMsg, f'carpet/lane/{n}', latched) for n in self.lanes}
        for n, pub in lane_pubs.items():
            pub.publish(self.path_msg(self.lanes[n]))
        # map -> odom from the tag correction, so RViz (and anything else) can use the map frame
        self.publish_tf = p('publish_tf', True)
        self.tf_future = p('tf_future_sec', 0.2)          # stamp ahead, like amcl's tolerance
        self.odom_frame = 'odom'
        self.odom_stamp = None
        self.tf_pub = TransformBroadcaster(self) if self.publish_tf else None
        self.create_subscription(Odometry, p('odom_topic', 'odom'), self.on_odom, 50)
        if self.gyro is not None:
            self.create_subscription(Imu, self.imu_topic, self.on_imu, 100)
            self.get_logger().info(f'waiting for {self.imu_topic}: heading from the wheels until it comes')
        diag_topic = p('diagnostics_topic', '/rosrider/diagnostics')   # '' = no check of the board
        if diag_topic:
            self.create_subscription(Diagnostics, diag_topic, self.on_diagnostics, 10)
        self.create_subscription(PoseWithCovarianceStamped, p('pose_topic', 'carpet_pose'),
                                 self.on_fix, 20)
        self.create_subscription(String, p('command_topic', 'card/command'), self.on_command, 10)
        # junction rule: one robot in the junction box at a time, between the robots in peers
        self.peers = [n.strip() for n in p('peers', '').split(',') if n.strip()]
        self.j_margin = p('junction_margin_m', 0.05)      # a robot this near the box is in it
        self.j_go_timeout = p('junction_go_timeout_sec', 20.0)
        self.zone_settle = p('zone_settle_sec', 0.5)      # announce wait this long before going
        # gap keeping: never closer than gap_m (centre to centre, along our path) behind a
        # peer that is on our path (within gap_lateral_m of it) up to gap_lookahead_m ahead
        self.gap_m = p('gap_m', 0.40)
        # tunable while running: ros2 param set /carpet_driver k_lateral 15.0
        self.add_on_set_parameters_callback(self.on_set_params)
        self.gap_lookahead = p('gap_lookahead_m', 1.5)
        self.gap_lateral = p('gap_lateral_m', 0.10)
        self.me = self.get_namespace().strip('/') or self.get_name()
        self.peer_pose = {}
        for peer in self.peers:
            self.create_subscription(
                PoseStamped, f'/{peer}/carpet/fused_pose',
                lambda m, peer=peer: self.peer_pose.__setitem__(
                    peer, (m.pose.position.x, m.pose.position.y, self.now())), 10)
        # the junction box, and the dock's corridor: the row of cells in front of the spots
        # (the carpet's; a track without those zones has no locks)
        zones = self.track.get('zones', {})
        self.junction = self.corridor = None
        if 'junction' in zones:
            (jx0, jy0), (jx1, jy1) = zones['junction']
            self.junction = ZoneLock(self, 'junction', (jx0, jy0, jx1, jy1), latched)
        if 'dock' in zones:
            (dx0, _), (dx1, dy1) = zones['dock']
            spot_y = max(sp['centre'][1] for sp in self.track['parking_spots'])
            self.corridor = ZoneLock(self, 'corridor', (dx0, spot_y + self.pitch / 2, dx1, dy1), latched)
        self.locks = {n: lk for n, lk in (('junction', self.junction), ('corridor', self.corridor)) if lk}
        self.create_timer(1.0 / self.hz, self.tick)
        self.pending_start = start_enabled
        self.publish_state()
        self.get_logger().info(
            f'carpet_driver: {track_file}\n  lanes ' +
            ', '.join(f'{n} {v.length:.2f} m (stop at s {self.lane_stops[n]})'
                      for n, v in self.lanes.items()) +
            f'\n  speed {self.speed_name}' + (
                f', starts {"counterclockwise (outer)" if self.reverse_start else "clockwise (inner)"}'
                if len(self.lanes) > 1 else ''))

    # ---------------------------------------------------------------- pose

    @property
    def odom_hist(self):
        '''The wheels' own odometry: the calibrations measure the wheels.'''
        return self.wheel_hist

    @property
    def T_mo(self):
        return self.fusion.T_mo

    def odom_at(self, t):
        '''The wheels' own odometry at time t.'''
        return hist_at(self.wheel_hist, t)

    def on_imu(self, msg):
        t = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        yaw = yaw_of(msg.orientation) if self.imu_yaw == 'orientation' else None
        self.gyro.add_imu(t, yaw, msg.angular_velocity.z)
        self.gyro_check.add_imu(t, yaw, msg.angular_velocity.z)
        bad = self.gyro_bad()
        if bad != self.gyro_was_bad:
            self.gyro_was_bad = bad
            if bad:                                      # (one severity per log call)
                self.get_logger().error(f'{self.gyro_says()}: not setting off like this. Leave the robot '
                                        'still; if it stays, restart the IMU with the robot standing')
            else:
                self.get_logger().info(f'{self.gyro_says()}: good')

    def gyro_bad(self):
        return self.gyro_max > 0 and self.gyro_check.rate is not None and \
            abs(math.degrees(self.gyro_check.rate)) > self.gyro_max

    def gyro_says(self):
        return f'{self.imu_topic} shows {math.degrees(self.gyro_check.rate):+.1f} deg/s standing still'

    def on_diagnostics(self, msg):
        why = motors_off(msg.power_status, msg.system_status)
        if why != self.board_off:
            self.board_off = why
            if why:
                self.get_logger().error(f'the board holds the motors off: {why} ({msg.bus_voltage:.1f} V)')
            else:
                self.get_logger().info(f'the board lets the motors run again ({msg.bus_voltage:.1f} V)')
        if why:
            self.bw_asked = None                         # nor start a calibration later
            if self.state != 'IDLE':
                self.go_idle(f'motors off: {why}')

    def not_ready(self):
        '''Why the robot may not set off now, or None.'''
        if self.board_off:
            return f'the board holds the motors off: {self.board_off}'
        if self.gyro is None or self.gyro_max <= 0 or not self.gyro.fresh(self.now()):
            return None                                  # no IMU: the wheels' heading
        if self.gyro_check.rate is None:
            return 'gyro not checked yet, it takes about 2 s of standing still'
        return self.gyro_says() if self.gyro_bad() else None

    def on_odom(self, msg):
        q = msg.pose.pose
        t = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        self.odom_frame, self.odom_stamp = msg.header.frame_id or 'odom', t
        wheels = (q.position.x, q.position.y, yaw_of(q.orientation))
        self.wheel_hist.append((t, wheels))
        tw = msg.twist.twist
        self.odom_v, self.odom_w = tw.linear.x, tw.angular.z
        self.gyro_check.add_wheels(t, tw.linear.x, tw.angular.z)
        if self.gyro is None:
            self.fusion.add_odom(t, wheels)
        else:
            self.fusion.add_odom(t, self.gyro.add_wheels(t, wheels))
            if self.gyro.stale != self.gyro_stale:
                self.gyro_stale = self.gyro.stale
                if self.gyro.stale:                      # (one severity per log call)
                    self.get_logger().warn(f'{self.imu_topic}: no data: heading from the wheels')
                else:
                    self.get_logger().info(f'{self.imu_topic}: heading from the IMU, distance from the wheels')
            if not self.gyro.stale:
                self.odom_w = self.gyro.w                # the body's real turn rate
        still = abs(self.odom_v) < 0.01 and abs(self.odom_w) < 0.05
        self.fusion.alpha = self.fix_alpha_still if still else self.fix_alpha
        if self.T_mo is None and self.start_spot >= 0:
            self.assume_parked()

    def spot_yaw(self, spot):
        '''How a robot parked on spot faces: its yaw_deg, else start_yaw_deg (north).'''
        return math.radians(spot['yaw_deg']) if 'yaw_deg' in spot else self.start_yaw

    def assume_parked(self):
        '''No tag fix yet (parked, the camera sees no whole tag): take the parked pose on
        start_spot. The first tag fixes correct it if the robot is somewhere else.'''
        spot = next(sp for sp in self.track['parking_spots'] if sp['n'] == self.start_spot)
        parked = (spot['centre'][0], spot['centre'][1], self.spot_yaw(spot))
        self.fusion.set_pose(parked)
        self.last_fix = self.now()
        self.get_logger().info(f'no tag fix yet, taking the parked pose: spot {self.start_spot}, '
                               f'heading {math.degrees(parked[2]):.0f} deg')

    def on_fix(self, msg):
        t = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        q = msg.pose.pose
        ok, off, od = self.fusion.add_fix(t, (q.position.x, q.position.y, yaw_of(q.orientation)))
        if not ok:
            if off is not None:
                self.get_logger().warn(f'tag fix {off:.2f} m off, ignored', throttle_duration_sec=1.0)
            return
        if self.cal is not None and self.cal['kind'] == 'spin':
            if self.cal['phase'] in ('spin', 'brake'):
                q0 = msg.pose.pose
                self.cal['fixes'].append((t, q0.position.x, q0.position.y, yaw_of(q0.orientation),
                                          self.odom_at(t)[2], self.cal['dir']))
        elif self.cal is not None and self.cal['kind'] == 'trim' and self.cal['phase'] in ('run', 'brake'):
            q0 = msg.pose.pose                           # the raw tag fix, for the fit
            self.cal['fixes'].append((t, q0.position.x, q0.position.y, yaw_of(q0.orientation)))
            self.cal['last_fix'] = self.now()
        self.last_fix = self.now()

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def pose(self):
        '''Fused pose now: correction o latest odom, pushed on by the wheels' own speed and
        turn rate (odometry's twist), not the last command: the robot may not be doing
        what it was told (a stalled pivot), and pushed on by the command the pose arrives
        where the robot is not. With /odom at 10 Hz and the steering at 20, every other
        tick is a push.'''
        return self.fusion.pose(self.now(), self.odom_v, self.odom_w)

    # ---------------------------------------------------------------- commands

    @property
    def v_max(self):
        return self.speed_v_max[self.speed_names.index(self.speed_name)]

    def on_command(self, msg):
        word = msg.data.strip()
        if self.state == 'IDLE' and word.startswith(('start', 'dock', 'calibrate_')):
            why = self.not_ready()
            if why:
                self.get_logger().warn(f'{word}: not setting off: {why}')
                self.publish_state()
                return
        if word == 'start':
            if self.state == 'IDLE':
                self.start()
        elif word == 'stop':
            if self.state != 'IDLE':
                self.state = 'STOPPING'
                self.get_logger().info('command stop: braking')
        elif word == 'estop':
            self.go_idle('command estop')
        if word in ('stop', 'estop'):
            self.cal_pending, self.cal, self.cal_deferred, self.bw_asked = False, None, False, None
        elif word in ('calibrate_trim', 'calibrate_spin'):
            self.ask_base_width(word[len('calibrate_'):])
        elif word == 'reverse':
            self.reverse()
        elif word == 'dock' or word.startswith('dock_') or word.startswith('dock '):
            n = word[5:].strip()
            self.dock(int(n) if n.isdigit() else self.start_spot)
        elif word.startswith('speed_') and word[6:] in self.speed_names:
            self.speed_name = word[6:]
            self.get_logger().info(f'speed {self.speed_name}: v_max {self.v_max:.2f} m/s')
        self.publish_state()

    def start(self):
        pose = self.pose()
        if pose is None and self.start_spot >= 0 and self.odom_hist:
            self.assume_parked()
            pose = self.pose()
        if pose is None:
            self.get_logger().warn('start: not localized yet (no tag fix, no odometry)')
            return
        # setting off (maybe parked, where the camera sees no whole tag): odometry holds
        # the pose, give it lost_sec from now to see tags
        self.last_fix = self.now()
        legs = self.plan(pose)
        if not legs:
            return
        self.legs, self.leg = legs, None
        self.state = 'DRIVE'
        self.next_leg(pose)

    def plan(self, pose):
        x, y, yaw = pose
        spots = self.track['parking_spots']
        spot = min(spots, key=lambda sp: math.hypot(x - sp['centre'][0], y - sp['centre'][1]))
        at_spot = math.hypot(x - spot['centre'][0], y - spot['centre'][1]) < self.spot_radius
        if 'lane' not in spot and at_spot:
            return self.plan_dock_exit(spot)              # (a spot on a lane: join the lane)
        if 'join_s' in spot and at_spot:                  # beside its lane: straight onto it
            name, s = spot['lane'], float(spot['join_s'])
            path = self.lanes[name]
            i = path.index(s)
            self.get_logger().info(f'start: straight onto the {name} lane at s {s:.2f}')
            return [Leg('path', 'onto the lane', path=Path([line((x, y), (path.x[i], path.y[i]))], cyclic=False),
                        through=True),
                    self.lane_leg(name, s)]
        # on the loop: the lane that runs the way the robot faces
        best = None
        for name, path in self.lanes.items():
            i, d = path.nearest(x, y)
            if math.cos(yaw - path.yaw[i]) > 0 and d < self.join_radius:
                if best is None or d < best[2]:
                    best = (name, i, d)
        if best is None:
            self.get_logger().warn(f'start: no lane within {self.join_radius} m running the way '
                                   f'the robot faces, at ({x:.2f}, {y:.2f}, {math.degrees(yaw):.0f} deg)')
            return []
        name, i, _ = best
        self.get_logger().info(f'start: joining the {name} lane at s {self.lanes[name].s[i]:.2f}')
        return [self.lane_leg(name, self.lanes[name].s[i])]

    # ---------------------------------------------------------------- calibrate

    def ask_base_width(self, kind):
        '''Read BASE_WIDTH from rosrider_node, then calibrate. Its value is the one odometry
        counts with (it takes a new one at once, ros2 param set), so the report goes by it.
        No rosrider_node (the simulation), no answer within 3 s, or a stop meanwhile: no
        calibration.'''
        log = self.get_logger()
        if self.bw_asked is not None:
            log.warn(f'calibrate {kind}: still waiting for {self.trim_node}')
            return
        if not self.trim_client.services_are_ready():
            log.warn(f'calibrate {kind}: no {self.trim_node} to read BASE_WIDTH from: not calibrating')
            return
        self.bw_asked = kind
        fut = self.trim_client.get_parameters(['BASE_WIDTH'])

        def answered():
            timer.cancel()
            kind_now, self.bw_asked = self.bw_asked, None
            if kind_now != kind:                                 # stop / estop meanwhile
                return
            try:
                bw = fut.result().values[0].double_value if fut.done() else None
            except Exception:                                    # noqa: BLE001
                bw = None
            if not bw or bw <= 0.0:
                log.warn(f'calibrate {kind}: no BASE_WIDTH from {self.trim_node}: not calibrating')
                return
            self.base_width = round(bw, 5)
            log.info(f'calibrate {kind}: BASE_WIDTH {self.base_width} m ({self.trim_node})')
            self.calibrate(kind)
            self.publish_state()
        timer = self.create_timer(3.0, lambda: answered() if not fut.done() else None)
        fut.add_done_callback(lambda _: answered())       # after the timer: it may run at once

    def calibrate(self, kind='trim'):
        '''Go to spot calibrate_spot, facing as parked there (closed loop, so any trim will
        do), then trim: calibrate_runs open-loop straight runs that way, each fitted and reported,
        back to the spot after each; spin: turns on the spot, both ways. Output only:
        nothing is set on the robot.'''
        if self.cal is not None or self.cal_pending or self.state == 'CALIBRATE':
            self.get_logger().warn('calibrate: already calibrating')
            return
        on_lane = self.leg is not None and self.leg.kind == 'lane' and self.state in ('DRIVE', 'WAIT')
        self.cal_kind = kind
        if self.state != 'IDLE' and not on_lane:
            # mid route (dock exit or entry, reverse, stopping): finish it, then come back here
            self.cal_deferred = True
            self.get_logger().info('calibrate: after this move')
            return
        spot = next((sp for sp in self.track['parking_spots'] if sp['n'] == self.cal_spot), None)
        pose = self.pose()
        if spot is None or pose is None:
            self.get_logger().warn('calibrate: no such spot, or not localized')
            return
        self.cal_left, self.cal_results = (self.cal_runs if kind == 'trim' else 1), []
        if self.state == 'IDLE':
            self.last_fix = self.now()                   # setting off: lost_sec from now
        here = min(self.track['parking_spots'],
                   key=lambda sp: math.hypot(pose[0] - sp['centre'][0], pose[1] - sp['centre'][1]))
        at_spot = math.hypot(pose[0] - here['centre'][0], pose[1] - here['centre'][1]) < self.spot_radius
        if self.state == 'IDLE' and at_spot:
            legs = self.spot_to_spot(here, spot) if here['n'] != spot['n'] else \
                [Leg('pivot', 'face as parked', yaw=self.spot_yaw(spot))]
            self.cal_pending = True
            self.legs, self.leg, self.state = legs, None, 'DRIVE'
            self.get_logger().info(f'calibrate {kind}: to spot {spot["n"]}, ' + {
                'trim': f'{self.cal_runs} runs',
                'spin': f'{self.spin_turns} turns each way'}[kind])
            self.next_leg(pose)
            return
        self.cal_pending = True
        self.dock(spot['n'])                             # from the loop: dock there first
        if not self.legs and self.state == 'IDLE':
            self.cal_pending = False

    def spot_to_spot(self, a, b):
        '''Parked on spot a nose north -> spot b, nose north (via the corridor north of the spots).'''
        pa, pb = np.array(a['centre'], float), np.array(b['centre'], float)
        ca, cb = pa + [0.0, self.pitch], pb + [0.0, self.pitch]
        along = 0.0 if pb[0] > pa[0] else math.pi
        return [Leg('path', 'dock', path=Path([line(pa, ca)], cyclic=False)),
                Leg('pivot', 'along the dock', yaw=along),
                Leg('path', 'dock', path=Path([line(ca, cb)], cyclic=False)),
                Leg('pivot', 'face south', yaw=-math.pi / 2),
                Leg('path', 'dock', path=Path([line(cb, pb)], cyclic=False)),
                Leg('pivot', f'turn round: on spot {b["n"]}', yaw=math.pi / 2)]

    def begin_calibration(self):
        self.cal_pending = False
        self.legs, self.leg = [], None
        self.state = 'CALIBRATE'
        if self.cal_kind == 'spin':
            self.cal = {'kind': 'spin', 'phase': 'settle', 't': self.now(), 'dir': 1,
                        'fixes': [], 'last_fix': None, 'acc': 0.0, 'yaw_last': None,
                        'odo': [], 'cum': 0.0, 'odo_t': None, 'turned': {}}
            self.get_logger().info(f'calibrate spin: settling {self.cal_settle} s')
            self.publish_state()
            return
        od = self.odom_hist[-1][1] if self.odom_hist else (0.0, 0.0, 0.0)
        self.cal = {'kind': 'trim', 'phase': 'settle', 't': self.now(), 'start': self.pose(), 'odom0': od,
                    'fixes': [], 'last_fix': None, 'run': self.cal_runs - self.cal_left + 1}
        self.get_logger().info(f'calibrate trim: run {self.cal["run"]}/{self.cal_runs}: settling '
                               f'{self.cal_settle} s')
        self.publish_state()

    def cal_tick(self, pose):
        c, now, dt = self.cal, self.now(), 1.0 / self.hz
        if c is None:
            self.go_idle('calibration cancelled')
            return
        if c['kind'] == 'spin':
            self.spin_tick(pose, c, now, dt)
            return
        if c['phase'] == 'settle':
            self.send(0.0, 0.0)
            if now - c['t'] >= self.cal_settle:
                c['start'] = pose
                c['odom0'] = self.odom_hist[-1][1]
                c['phase'], c['t'] = 'run', now
                self.get_logger().info(f'calibrate trim: running straight at {self.cal_v:.2f} m/s, w = 0')
            return
        x0, y0, h0 = c['start']
        e = -math.sin(h0) * (pose[0] - x0) + math.cos(h0) * (pose[1] - y0)
        od = self.odom_hist[-1][1]
        od_dist = math.hypot(od[0] - c['odom0'][0], od[1] - c['odom0'][1])
        spot = next(sp for sp in self.track['parking_spots'] if sp['n'] == self.cal_spot)
        if c['phase'] == 'run':
            why = None
            if 'lane' not in spot and pose[1] >= self.cal_end_y:      # carpet: the top road
                why = 'reached the end'
            elif od_dist >= self.cal_max_dist:
                why = f'{self.cal_max_dist} m done (odometry)'
            elif abs(e) > self.cal_max_lateral:
                why = f'drifted {e:+.2f} m sideways'
            elif c['last_fix'] is not None and now - c['last_fix'] > self.cal_tag_lost:
                why = f'no tag fix for {self.cal_tag_lost} s'
            elif c['last_fix'] is None and od_dist > 0.5:
                why = 'no tag fix in the first 0.5 m'
            elif not self.on_floor(pose, self.cmd[0] ** 2 / (2 * self.decel) + self.cal_edge):
                why = "near the floor's edge"
            if why:
                c['phase'], c['why'] = 'brake', why
            else:
                self.send(min(self.cal_v, self.cmd[0] + self.accel * dt), 0.0)
                return
        if c['phase'] == 'brake':
            v = max(self.cmd[0] - self.decel * dt, 0.0)
            self.send(v, 0.0)
            if v > 0.0:
                return
            self.cal_report()
            self.cal = None
            self.cal_left -= 1
            # back to the spot: turn round, straight back to it, turn round again
            pb = np.array(spot['centre'], float)
            h = self.spot_yaw(spot)
            legs = [Leg('pivot', 'face back', yaw=wrap(h + math.pi)),
                    Leg('path', 'back to the spot', path=Path([line(pose[:2], pb)], cyclic=False)),
                    Leg('pivot', f'turn round: on spot {spot["n"]}', yaw=h)]
            self.cal_pending = self.cal_left > 0
            if not self.cal_pending:
                self.cal_summary()
            self.last_fix = max(self.last_fix or 0.0, now - self.lost_sec / 2)
            self.legs, self.leg, self.state = legs, None, 'DRIVE'
            self.next_leg(pose)

    def cal_report(self):
        c, log = self.cal, self.get_logger()
        F = np.array(c['fixes'])
        res = {'kind': 'trim', 'run': c['run'], 'time': datetime.datetime.now().isoformat(timespec='seconds'),
               'speed': self.cal_v, 'stopped': c['why'], 'fixes': int(len(F))}
        if len(F) < 8:
            log.warn(f'calibrate trim: run {c["run"]}: only {len(F)} tag fixes while moving, no fit')
            self.cal_results.append(res)
            return
        x0, y0, h0 = c['start']
        u = np.cos(h0) * (F[:, 1] - x0) + np.sin(h0) * (F[:, 2] - y0)
        e = -np.sin(h0) * (F[:, 1] - x0) + np.cos(h0) * (F[:, 2] - y0)
        m = u > self.cal_fit_skip
        if m.sum() < 6:
            m = np.ones(len(u), bool)
        cc, b, a = (float(v) for v in np.polyfit(u[m], e[m], 2))
        k = 2 * cc                                       # 1/m, + = curves left
        fit_rms = float(np.sqrt(np.mean((np.polyval([cc, b, a], u[m]) - e[m]) ** 2)))
        # first and last tag fixes vs wheel odometry over the same stretch
        f0, f1 = F[:3].mean(axis=0), F[-3:].mean(axis=0)
        yaw_t = wrap(math.atan2(np.sin(F[-3:, 3]).mean(), np.cos(F[-3:, 3]).mean()) -
                     math.atan2(np.sin(F[:3, 3]).mean(), np.cos(F[:3, 3]).mean()))
        o0, o1 = self.odom_at(f0[0]), self.odom_at(f1[0])
        d_tag = math.hypot(f1[1] - f0[1], f1[2] - f0[2])
        d_odo = math.hypot(o1[0] - o0[0], o1[1] - o0[1])
        yaw_o = wrap(o1[2] - o0[2])
        res.update({
            'run_length_m': round(float(u.max() - u.min()), 3),
            'curvature': round(float(k), 5),
            'radius_m': round(1 / k, 2) if abs(k) > 1e-6 else None,
            'drift_at_1m_mm': round(float(k) / 2 * 1000, 1),
            'heading_offset_deg': round(math.degrees(math.atan(b)), 2),
            'heading_change_tags_deg': round(math.degrees(yaw_t), 2),
            'heading_change_odom_deg': round(math.degrees(yaw_o), 2),
            'odom_scale': round(d_tag / d_odo, 4) if d_odo > 0.05 else None,
            'fit_rms_mm': round(fit_rms * 1000, 1),
            'trim_change': round(float(k * self.base_width / 2), 5),
        })
        self.cal_results.append(res)
        log.info(
            f'calibrate trim: run {c["run"]} ({c["why"]}): {res["run_length_m"]:.2f} m, {len(F)} fixes\n'
            f'  curvature {k:+.4f} 1/m ({"left" if k > 0 else "right"}, '
            f'{abs(k) / 2 * 1000:.1f} mm drift at 1 m), fit rms {res["fit_rms_mm"]} mm\n'
            f'  heading change: tags {res["heading_change_tags_deg"]:+.2f} deg, '
            f'odometry {res["heading_change_odom_deg"]:+.2f} deg\n'
            f'  distance: odometry / tags scale {res["odom_scale"]}\n'
            f'  trim change (model, + trim turns right): {res["trim_change"]:+.5f}')
        self.cal_append(res)

    def cal_summary(self):
        ks = [r['curvature'] for r in self.cal_results if 'curvature' in r]
        out = {'kind': 'trim', 'runs': self.cal_results}
        if ks:
            out.update({'curvature_mean': round(float(np.mean(ks)), 5),
                        'curvature_std': round(float(np.std(ks)), 5),
                        'trim_change_mean': round(float(np.mean(ks) * self.base_width / 2), 5)})
            self.get_logger().info(
                f'calibrate trim: {len(ks)} runs: curvature {out["curvature_mean"]:+.4f} '
                f'+- {out["curvature_std"]:.4f} 1/m, trim change {out["trim_change_mean"]:+.5f} '
                f'(history in {self.history("trim")})')
        self.cal_pub.publish(String(data=yaml.safe_dump(out, sort_keys=False)))
        if ks:
            self.set_trim(out['trim_change_mean'])

    def set_trim(self, change):
        '''TRIM_CONSTANT on the board += change (at most trim_max_step): read it, then set it.
        For this session only: rosrider_node starts from param/duckiebot.yaml again.'''
        log = self.get_logger()
        if not self.trim_client.services_are_ready():
            log.warn(f'calibrate trim: no {self.trim_node} parameter service: trim not set')
            return
        step = max(min(change, self.trim_max_step), -self.trim_max_step)

        def got(fut):
            try:
                old = fut.result().values[0].double_value
            except Exception as ex:                      # noqa: BLE001 - report, never stop
                log.warn(f'calibrate trim: TRIM_CONSTANT not read: {ex}')
                return
            new = round(old + step, 5)

            def done(fut2):
                try:
                    ok = fut2.result().results[0]
                except Exception as ex:                  # noqa: BLE001
                    log.warn(f'calibrate trim: TRIM_CONSTANT not set: {ex}')
                    return
                if not ok.successful:
                    log.warn(f'calibrate trim: TRIM_CONSTANT not set: {ok.reason}')
                    return
                log.info(f'calibrate trim: TRIM_CONSTANT {old:+.5f} -> {new:+.5f} on the board, '
                         f'for this session (to keep it: TRIM_CONSTANT: {new} in param/duckiebot.yaml)')
                self.cal_append({'kind': 'trim', 'time': datetime.datetime.now().isoformat(timespec='seconds'),
                                 'trim_constant_before': old, 'trim_constant_set': new,
                                 'change_wanted': change, 'max_step': self.trim_max_step})
            self.trim_client.set_parameters([Parameter('TRIM_CONSTANT', Parameter.Type.DOUBLE, new)],
                                            callback=done)
        fut = self.trim_client.get_parameters(['TRIM_CONSTANT'], callback=got)

        def no_answer():
            timer.cancel()
            if not fut.done():
                log.warn(f'calibrate trim: {self.trim_node} did not answer: trim not set')
        timer = self.create_timer(5.0, no_answer)

    def spin_tick(self, pose, c, now, dt):
        '''settle -> spin counterclockwise spin_turns -> brake -> settle -> the same
        clockwise -> report, face north, done.'''
        t_odo, (_, _, yaw) = self.odom_hist[-1]
        if c['yaw_last'] is not None:
            c['acc'] += wrap(yaw - c['yaw_last'])        # odometry's turn, unwrapped
            c['cum'] += wrap(yaw - c['yaw_last'])        # the same, never reset: for the report
        c['yaw_last'] = yaw
        if t_odo != c['odo_t']:
            c['odo_t'] = t_odo
            c['odo'].append((t_odo, c['cum']))
        if c['phase'] == 'settle':
            self.send(0.0, 0.0)
            if now - c['t'] < self.cal_settle:
                return
            if c.get('done_dirs', 0) == 2:
                self.spin_report()
                self.cal_done(pose, now)
                return
            c['phase'], c['acc'] = 'spin', 0.0
            self.get_logger().info(f'calibrate spin: {self.spin_turns} turns '
                                   f'{"counterclockwise" if c["dir"] > 0 else "clockwise"} '
                                   f'at {self.spin_w:.2f} rad/s')
            return
        goal = 2 * math.pi * self.spin_turns
        w = abs(self.cmd[1])
        if c['phase'] == 'spin':
            # brake so as to stop at the goal (odometry's count)
            if goal - abs(c['acc']) <= w * w / (2 * self.spin_alpha) + w * dt:
                c['phase'] = 'brake'
            else:
                self.send(0.0, c['dir'] * min(self.spin_w, w + self.spin_alpha * dt))
                return
        if c['phase'] == 'brake':
            w = max(w - self.spin_alpha * dt, 0.0)
            self.send(0.0, c['dir'] * w)
            if w > 0.0:
                return
            c['done_dirs'] = c.get('done_dirs', 0) + 1
            c['turned']['ccw' if c['dir'] > 0 else 'cw'] = c['acc']
            c['dir'] = -c['dir']
            c['phase'], c['t'] = 'settle', now

    def cal_done(self, pose, now):
        '''Calibration over: face as parked again (the route's end makes us idle).'''
        self.cal = None
        self.last_fix = max(self.last_fix or 0.0, now - self.lost_sec / 2)
        spot = next(sp for sp in self.track['parking_spots'] if sp['n'] == self.cal_spot)
        self.legs, self.leg, self.state = [Leg('pivot', 'face as parked', yaw=self.spot_yaw(spot))], None, 'DRIVE'
        self.next_leg(pose)

    def history(self, kind):
        return os.path.expanduser(self.cal_history.replace('{kind}', kind))

    def cal_append(self, res):
        '''Append one result to its routine's history file.'''
        path = self.history(res['kind'])
        try:
            os.makedirs(os.path.dirname(path), exist_ok=True)
            with open(path, 'a') as f:
                yaml.safe_dump([res], f, sort_keys=False)
        except Exception as ex:                          # never let the log stop the robot
            self.get_logger().warn(f'calibrate: history not written: {ex}')

    def cal_write(self, res):
        self.cal_pub.publish(String(data=yaml.safe_dump(res, sort_keys=False)))
        self.cal_append(res)

    def spin_report(self):
        c, log = self.cal, self.get_logger()
        F = np.array(c['fixes']) if c['fixes'] else np.zeros((0, 6))
        res = {'kind': 'spin', 'time': datetime.datetime.now().isoformat(timespec='seconds'),
               'turns_each_way': self.spin_turns, 'w': self.spin_w, 'fixes': int(len(F)),
               'base_width_assumed': self.base_width, 'base_width_from': self.trim_node}
        out_dirs = {}
        for d, name in ((1, 'ccw'), (-1, 'cw')):
            G = F[F[:, 5] == d] if len(F) else F
            if len(G) < 20:
                log.warn(f'calibrate spin: {name}: only {len(G)} tag fixes, no fit')
                continue
            O = np.array(c['odo'])
            d_tag, d_odo, ty = spin_turned(G[:, 0], G[:, 3], O[:, 0], O[:, 1])
            if abs(d_tag) < 1.0:
                log.warn(f'calibrate spin: {name}: the tags saw only {math.degrees(d_tag):.0f} deg')
                continue
            out_dirs[name] = {
                'turned_tags_deg': round(math.degrees(d_tag), 1),
                'turned_odom_deg': round(math.degrees(d_odo), 1),
                'odom_over_tags': round(d_odo / d_tag, 4),
                'base_width_effective_m': round(self.base_width * d_odo / d_tag, 5),
                'largest_fix_gap_deg': round(math.degrees(float(np.abs(np.diff(ty)).max())), 1),
                'turned_odom_all_deg': round(math.degrees(c['turned'].get(name, 0.0)), 1),
            }
        res.update(out_dirs)
        lines = [f'calibrate spin: {len(F)} fixes']
        for name, v in out_dirs.items():
            lines.append(f'  {name}: turned tags {v["turned_tags_deg"]:+.1f} deg, odometry '
                         f'{v["turned_odom_deg"]:+.1f} deg (of {v["turned_odom_all_deg"]:+.1f} in all), '
                         f'largest gap between fixes {v["largest_fix_gap_deg"]} deg '
                         f'-> base width {v["base_width_effective_m"]} m')
        if out_dirs:
            bw = [v['base_width_effective_m'] for v in out_dirs.values()]
            res['base_width_effective_m'] = round(float(np.mean(bw)), 5)
            lines.append(f'  effective wheel separation {res["base_width_effective_m"]:.5f} m '
                         f'(BASE_WIDTH now {self.base_width}; history in {self.history("spin")})')
        log.info('\n'.join(lines))
        self.cal_write(res)

    def reverse(self):
        '''Switch lanes (and so direction): brake, turn on the spot to face the other lane,
        across to it, turn on the spot to its direction, go on round. Drops a pending dock.'''
        leg = self.leg
        if len(self.lanes) < 2:
            self.get_logger().warn('reverse: this track has one lane')
            return
        if leg is None or leg.kind != 'lane' or self.state not in ('DRIVE', 'WAIT'):
            self.get_logger().warn('reverse: only while driving a lane')
            return
        if self.legs:
            self.get_logger().info('reverse: pending dock dropped')
        self.legs, leg.exit_s = [], None
        if self.junction is not None and self.junction.state == 'wait':
            self.junction.set('free')                    # leaving the stop line the other way
        self.state = 'REVERSING'
        self.get_logger().info(f'reverse: braking, then over to the '
                               f'{"outer" if leg.name == "inner" else "inner"} lane')

    def begin_reverse(self, pose):
        other = 'outer' if self.leg.name == 'inner' else 'inner'
        path = self.lanes[other]
        i, d = path.nearest(pose[0], pose[1])
        q = np.array([path.x[i], path.y[i]])
        legs = []
        if d > 0.03:
            p = np.array(pose[:2])
            legs += [Leg('pivot', f'face the {other} lane', yaw=math.atan2(*(q - p)[::-1])),
                     Leg('path', f'over to the {other} lane', path=Path([line(p, q)], cyclic=False))]
        legs += [Leg('pivot', f'turn to the {other} lane', yaw=float(path.yaw[i])),
                 self.lane_leg(other, float(path.s[i]))]
        self.legs, self.leg = legs, None
        self.state = 'DRIVE'
        self.next_leg(pose)

    def dock(self, n):
        '''Park on spot n (from the lane being driven, or from IDLE on the loop). A spot on
        a lane: drive on round to it and stop there. Else leave the loop at the junction
        into the spur and park on the spot, nose north.'''
        spot = next((sp for sp in self.track['parking_spots'] if sp['n'] == n), None)
        if spot is None:
            self.get_logger().warn(f'dock: no parking spot {n}')
            return
        if self.state == 'IDLE':
            pose = self.pose()
            if pose is not None and 'lane' in spot:      # on it already: no lap round to it
                dx, dy, yaw = pose[0] - spot['centre'][0], pose[1] - spot['centre'][1], self.spot_yaw(spot)
                if math.hypot(dx, dy) < self.spot_radius and dx * math.cos(yaw) + dy * math.sin(yaw) > -0.05:
                    self.get_logger().info(f'dock: already on spot {n}')
                    self.last_fix = self.now()
                    self.legs = [Leg('pivot', f'parked on spot {n}: face as parked', yaw=yaw)]
                    self.next_leg(pose)
                    return
            legs = self.plan(pose) if pose is not None else []
            if not legs or legs[0].kind != 'lane':
                self.get_logger().warn('dock: not on the loop (or not localized)')
                return
            self.last_fix = max(self.last_fix or 0.0, self.now() - self.lost_sec / 2)
            self.legs, self.leg = legs, None
            self.state = 'DRIVE'
            self.next_leg(pose)
        lane_leg = self.leg if self.leg is not None and self.leg.kind == 'lane' else None
        if self.state == 'PIVOT' and self.legs and self.legs[0].kind == 'lane':
            self.dock_next = n                           # turning to the lane first: next_leg docks
            self.get_logger().info(f'dock: spot {n}, once on the lane')
            return
        if lane_leg is None or self.state == 'STOPPING':
            self.get_logger().warn('dock: only from the loop lanes')
            return
        lane = lane_leg.name
        if 'lane' in spot:
            if spot['lane'] != lane:
                self.get_logger().warn(f'dock: spot {n} is on the {spot["lane"]} lane, not {lane}')
                return
            # on the lane at s; or off it (leave_s): stop on the lane at leave_s, straight
            # from there onto the spot
            park_s = float(spot['leave_s'] if 'leave_s' in spot else spot['s'])
            while park_s < lane_leg.s_u + 0.05:
                park_s += lane_leg.path.length
            lane_leg.park_s, lane_leg.exit_s = park_s, None
            self.legs = [Leg('pivot', f'parked on spot {n}: face as parked', yaw=self.spot_yaw(spot))]
            if 'leave_s' in spot:
                path = lane_leg.path
                i = path.index(float(spot['leave_s']))
                self.legs.insert(0, Leg('path', f'to spot {n}', path=Path(
                    [line((path.x[i], path.y[i]), spot['centre'])], cyclic=False)))
            self.get_logger().info(f'dock: on round the {lane} lane to spot {n}' +
                                   (f', off it at s {spot["leave_s"]}' if 'leave_s' in spot else ''))
            return
        exit_s, legs = self.plan_dock_entry(lane, spot)
        L = lane_leg.path.length
        while exit_s < lane_leg.s_u + 0.05:
            exit_s += L
        lane_leg.exit_s = exit_s
        self.legs = legs
        self.get_logger().info(f'dock: leaving the {lane} lane at the junction for spot {n}')

    def plan_dock_entry(self, lane, spot):
        '''From the lane into the spur's entry lane (inner: right turn, outer: left turn,
        across the inner lane), down to the dock's corridor (one cell north of the spots),
        along it, then forward onto the spot and turn round: parked nose north.
        Returns (s on the lane where the turn starts, legs).'''
        tr = self.track
        x_in, y_mouth = tr['spur_lanes']['spur_in']['line'][0]
        top = max((g for g in tr['lanes'][lane]['segments'] if g['type'] == 'line' and
                   abs(g['start'][1] - g['end'][1]) < 1e-6), key=lambda g: g['start'][1])
        y_lane = top['start'][1]
        east = top['end'][0] > top['start'][0]
        y_end = y_mouth - self.pitch / 2                   # the turn ends inside the spur
        r = y_lane - y_end
        p0 = np.array([x_in - r if east else x_in + r, y_lane])
        arc, end = turn(p0, 0.0 if east else math.pi, r, -math.pi / 2 if east else math.pi / 2)
        if abs(end[0] - x_in) > 1e-6:
            raise RuntimeError('dock: turn-in geometry')
        i, _ = self.lanes[lane].nearest(*p0)
        c = np.array(spot['centre'], float)
        corridor = c + [0.0, self.pitch]
        legs, start = [], end
        if self.peers:                                     # wait in the spur for the corridor
            g = np.array([x_in, self.corridor.box[3] + self.pitch / 2])
            legs += [Leg('path', 'spur', path=Path([arc, line(end, g)], cyclic=False)),
                     Leg('gate', 'corridor')]
            arc, start = None, g
        head = [arc] if arc is not None else []
        if abs(c[0] - x_in) < 0.01:                        # spot in line with the spur
            legs.append(Leg('path', 'spur', path=Path(head + [line(start, c)], cyclic=False)))
        else:
            q = np.array([x_in, corridor[1]])
            along = 0.0 if c[0] > x_in else math.pi
            legs += [Leg('path', 'spur', path=Path(head + [line(start, q)], cyclic=False)),
                     Leg('pivot', 'turn left' if along == 0.0 else 'turn right', yaw=along),
                     Leg('path', 'dock', path=Path([line(q, corridor)], cyclic=False)),
                     Leg('pivot', 'turn right' if along == 0.0 else 'turn left', yaw=-math.pi / 2),
                     Leg('path', 'dock', path=Path([line(corridor, c)], cyclic=False))]
        legs.append(Leg('pivot', f'turn round: parked on spot {spot["n"]}', yaw=math.pi / 2))
        return float(self.lanes[lane].s[i]), legs

    def lane_leg(self, name, s_start):
        return Leg('lane', name, path=self.lanes[name], s_start=s_start, stops=self.lane_stops[name])

    def plan_dock_exit(self, spot):
        '''Spot (parked nose north): one cell forward, turn on the spot towards the spur,
        along to the spur's exit lane, turn north on the spot, up to the spur stop line,
        stop, join the lane with a quarter turn.'''
        tr = self.track
        p0 = np.array(spot['centre'], float)
        p1 = p0 + [0.0, self.pitch]
        x_out = tr['spur_lanes']['spur_out']['line'][0][0]
        p2 = np.array([x_out, p1[1]])
        across = 0.0 if x_out > p1[0] else math.pi          # east or west to the spur
        side = lambda a, b: 'turn left' if wrap(b - a) > 0 else 'turn right'   # noqa: E731
        stop = next(ln for ln in tr['lines'] if ln['name'] == 'stop_spur')
        p3 = np.array([x_out, stop['centre'][1]])
        lane = 'outer' if self.reverse_start else 'inner'
        top = max((g for g in tr['lanes'][lane]['segments'] if g['type'] == 'line' and
                   abs(g['start'][1] - g['end'][1]) < 1e-6), key=lambda g: g['start'][1])
        r = top['start'][1] - p3[1]
        arc, end = turn(p3, math.pi / 2, r, -math.pi / 2 if lane == 'inner' else math.pi / 2)
        up = Path([line(p2, p3), arc], cyclic=False)
        i, _ = self.lanes[lane].nearest(*end)
        self.get_logger().info(
            f'start: dock spot {spot["n"]} -> spur -> {lane} lane at s {self.lanes[lane].s[i]:.2f}')
        legs = [Leg('gate', 'corridor')] if self.peers else []
        legs += [Leg('path', 'dock', path=Path([line(p0, p1)], cyclic=False))]
        if abs(p2[0] - p1[0]) > 0.01:                       # not already in the spur's lane
            legs += [Leg('pivot', side(math.pi / 2, across), yaw=across),
                     Leg('path', 'dock', path=Path([line(p1, p2)], cyclic=False)),
                     Leg('pivot', side(across, math.pi / 2), yaw=math.pi / 2)]
        return legs + [
                Leg('path', 'spur', path=up, stops=[float(np.linalg.norm(p3 - p2))], through=True),
                self.lane_leg(lane, self.lanes[lane].s[i])]

    # ---------------------------------------------------------------- driving

    def next_leg(self, pose):
        if not self.legs:
            if self.cal_pending:
                self.begin_calibration()
            else:
                self.go_idle('route done')
            return
        leg = self.legs.pop(0)
        if leg.kind not in ('pivot', 'gate'):
            i, _ = leg.path.nearest(pose[0], pose[1]) if leg.kind == 'path' else \
                (leg.path.index(leg.s_start), 0)
            if abs(wrap(pose[2] - leg.path.yaw[i])) > 0.5:    # facing away: turn first
                self.legs.insert(0, leg)
                leg = Leg('pivot', 'line up', yaw=float(leg.path.yaw[i]))
            else:
                leg.i = i
                leg.s_u = float(leg.path.s[i])           # progress, unwrapped on lanes
                L = leg.path.length
                if leg.kind == 'lane':
                    leg.targets = sorted(s + k * L for s in leg.stops for k in (0, 1)
                                         if s + k * L - self.stop_offset > leg.s_u + 0.05)
                else:
                    leg.targets = [s for s in leg.stops if s - self.stop_offset > leg.s_u + 0.05]
        leg.ok = 0
        self.leg = leg
        self.state = {'pivot': 'PIVOT', 'gate': 'GATE'}.get(leg.kind, 'DRIVE')
        self.get_logger().info(f'{self.state.lower()}: {leg.name}')
        self.publish_state()
        if leg.kind == 'lane' and self.dock_next is not None:
            n, self.dock_next = self.dock_next, None
            self.dock(n)

    def tick(self):
        if self.pending_start and self.pose() is not None and self.not_ready() is None:
            self.pending_start = False
            self.start()
        pose = self.pose()
        self.publish_map_odom()
        if pose is not None:
            for lock in self.locks.values():
                lock.update(pose)
        if self.cal_deferred and (self.state == 'IDLE' or (
                self.leg is not None and self.leg.kind == 'lane' and self.state in ('DRIVE', 'WAIT'))):
            self.cal_deferred = False
            self.calibrate(self.cal_kind)
        if pose is not None:
            self.publish_pose(pose)
            self.publish_zone(pose)
        if self.state == 'IDLE':
            if self.zeros_left > 0:
                self.zeros_left -= 1
                self.send(0.0, 0.0)
            return
        if self.state == 'CALIBRATE':
            self.cal_tick(pose)
            return
        if pose is None or self.last_fix is None or self.now() - self.last_fix > self.lost_sec:
            self.go_idle(f'no tag fix for {self.lost_sec} s: stopped')
            return
        dt = 1.0 / self.hz
        leg = self.leg
        if self.state == 'STOPPING' and (leg is None or leg.kind == 'pivot' or self.cmd[0] < 0.01):
            self.go_idle('stopped')
            return
        if self.state == 'REVERSING' and self.cmd[0] < 0.01:
            self.begin_reverse(pose)
            return
        if self.state == 'WAIT':
            if self.now() >= self.wait_until:
                blocker = self.junction.blocker() if self.junction is not None else None
                if blocker is None:
                    if self.peers and self.junction is not None:
                        self.junction.set('go', self.now())
                    self.state = 'DRIVE'
                    self.publish_state()
                else:
                    self.get_logger().info(f'waiting for the junction: {blocker}',
                                           throttle_duration_sec=3.0)
            self.send(0.0, 0.0)
            return
        if leg.kind == 'gate':                           # wait here until the zone is ours
            lock = self.locks[leg.name]
            self.last_fix = self.now()                   # standing still: odometry holds
            if lock.state != 'wait':
                lock.set('wait', self.now())
            self.send(0.0, 0.0)
            if self.now() - lock.t < self.zone_settle:    # let the peers hear us, and we them
                return
            blocker = lock.blocker()
            if blocker is None:
                lock.set('go', self.now())
                self.next_leg(pose)
            else:
                self.get_logger().info(f'waiting for the {leg.name}: {blocker}',
                                       throttle_duration_sec=3.0)
            return
        if leg.kind == 'pivot':
            e, ep = self.pivot_error(leg.yaw, pose)
            if abs(ep) < self.pivot_tol:                 # coast in, stand, let the fixes settle
                self.send(0.0, 0.0)
                leg.ok = leg.ok + 1 if abs(e) < self.pivot_tol else 0
                if leg.ok >= max(3, round(self.pivot_settle * self.hz)):
                    self.next_leg(pose)
                return
            leg.ok = 0                                   # out again: turn on
            w = max(min(self.pivot_kp * ep, self.pivot_w_max), -self.pivot_w_max)
            self.send(0.0, self.pivot_floor(w, ep))
            return

        path = leg.path
        i, d = path.nearest(pose[0], pose[1], hint=leg.i)
        ds = path.s[i] - path.s[leg.i]
        if path.cyclic:
            ds = (ds + path.length / 2) % path.length - path.length / 2
        leg.i, leg.s_u = i, leg.s_u + ds
        # where to be stopped next: a stop line or the end of the path
        if leg.exit_s is not None:
            if leg.s_u >= leg.exit_s - 0.01:
                self.next_leg(pose)                      # off the lane, into the spur
                return
            leg.targets = [t for t in leg.targets if t < leg.exit_s]
        hold, kind = (leg.targets[0] - self.stop_offset, 'stop') if leg.targets else \
            ((path.length, 'end') if not path.cyclic and not leg.through else (None, None))
        if leg.park_s is not None and (hold is None or leg.park_s < hold):
            hold, kind = leg.park_s, 'end'               # parking on the lane: the route's end
        if not path.cyclic and leg.through and not leg.targets and leg.s_u >= path.length - 0.02:
            self.next_leg(pose)                          # on into the lane, at speed
            return
        v_cmd = self.cmd[0]
        if self.state in ('STOPPING', 'REVERSING'):
            v_des = 0.0
        else:
            v_des = self.v_max
            if hold is not None:
                rem = hold - leg.s_u
                v_des = min(v_des, math.sqrt(2 * self.decel * max(rem, 0.0)))
                if rem < 0.01 or (rem < 0.03 and v_cmd < 0.02):
                    self.send(0.0, 0.0)
                    if kind == 'stop':
                        leg.targets.pop(0)
                        if path.cyclic:
                            leg.targets.append(hold + self.stop_offset + path.length)
                        self.state, self.wait_until = 'WAIT', self.now() + self.stop_sec
                        if self.peers and self.junction is not None:
                            self.junction.set('wait', self.now())
                        self.get_logger().info(f'stop line ({leg.name}): waiting {self.stop_sec} s')
                        self.publish_state()
                    else:
                        self.next_leg(pose)
                    return
        gap = self.gap_ahead(path, i) if self.peers else None
        if gap is not None and gap[1] - self.gap_m < 0.5:
            v_des = min(v_des, math.sqrt(2 * self.decel * max(gap[1] - self.gap_m, 0.0)))
            if v_des < 0.05:
                self.get_logger().info(f'keeping the gap to {gap[0]} ({gap[1]:.2f} m ahead)',
                                       throttle_duration_sec=3.0)
        v_des = min(v_des, self.curve_speed(path, path.s[i]))
        dv = v_des - v_cmd
        v = v_cmd + max(min(dv, self.accel * dt), -1.5 * self.decel * dt)
        v = max(v, 0.0)
        # steering
        dx, dy = pose[0] - path.x[i], pose[1] - path.y[i]
        yp = path.yaw[i]
        e_lat = -math.sin(yp) * dx + math.cos(yp) * dy
        e_head = wrap(pose[2] - yp)
        vv = max(v, 0.05)
        kappa = path.k_mean(path.s[i] + vv * self.ff_preview, vv * self.ff_avg)
        w = v * (kappa - self.k_heading * e_head - self.k_lateral * e_lat)
        if v < 0.03:                                     # starting off: hold the heading
            w = -2.0 * e_head
        w = max(min(w, self.w_max), -self.w_max)
        over = (abs(v) + abs(w) * self.wheel_b / 2) / self.wheel_v_max
        if over > 1.0:                                   # a wheel past its top speed: scale (v, w)
            v, w = v / over, w / over                    # whole, the same curve, slower
        self.send(v, w)

    def on_floor(self, pose, ahead):
        '''Is the point ahead m in front of pose on the printed floor (the carpet or the mat:
        the tag grid, half a pitch round its outer tags)?'''
        g = self.track['carpet']
        x = pose[0] + ahead * math.cos(pose[2])
        y = pose[1] + ahead * math.sin(pose[2])
        h = self.pitch / 2
        return -h <= x <= (g['nx'] - 1) * self.pitch + h and -(g['ny'] - 1) * self.pitch - h <= y <= h

    def curve_speed(self, path, s):
        '''The fastest v now that lets the outer wheel stay under wheel_speed_max in every
        curve up to corner_lookahead_m ahead, braking at linear_decel to reach it.'''
        best, d, step = float('inf'), 0.0, 0.02
        g = (1.0 + self.corner_headroom) * self.wheel_b / 2
        while d <= self.corner_look:
            k = abs(path.k_mean(s + d, 0.04))
            vc = self.wheel_v_max / (1.0 + k * g)
            best = min(best, math.sqrt(vc * vc + 2 * self.decel * d))
            d += step
        return best

    LIVE = {'k_lateral': 'k_lateral', 'k_heading': 'k_heading', 'ff_preview_sec': 'ff_preview',
            'ff_avg_sec': 'ff_avg',
            'fix_alpha': 'fix_alpha', 'fix_alpha_still': 'fix_alpha_still',
            'pivot_w_min': 'pivot_w_min', 'pivot_lead_sec': 'pivot_lead',
            'pivot_settle_sec': 'pivot_settle', 'pivot_kp': 'pivot_kp',
            'gyro_still_max_dps': 'gyro_max',
            'wheel_speed_max': 'wheel_v_max', 'corner_headroom': 'corner_headroom'}

    def on_set_params(self, params):
        '''The gains above take effect at once (the next tick); others need a restart.'''
        for prm in params:
            if prm.name in self.LIVE:
                setattr(self, self.LIVE[prm.name], float(prm.value))
                self.get_logger().info(f'{prm.name} = {float(prm.value):g}')
            elif prm.name == 'pivot_tol_deg':
                self.pivot_tol = math.radians(float(prm.value))
                self.get_logger().info(f'pivot_tol_deg = {float(prm.value):g}')
        return SetParametersResult(successful=True)

    def pivot_error(self, target, pose):
        '''(error now, error once the turn has coasted out). The wheels may keep turning
        up to pivot_lead_sec after w = 0 (gazebo's motors do), so the pivot stops early on
        the second. It only stops early, never turns back on it: where the turn rate
        shows at once (the robot's odometry) the prediction overshoots, and turning back
        on it flips the sign every step, a vibration on the spot. Past the target the
        second is 0: coast.'''
        e = wrap(target - pose[2])
        ep = wrap(e - self.odom_w * self.pivot_lead)
        return e, (ep if ep * e > 0 else 0.0)

    def pivot_floor(self, w, e):
        '''w raised to pivot_w_min (the motors' slowest turn), but never more than turns
        the error e that is left in one control step: else it steps over pivot_tol and
        back, round and round.'''
        return math.copysign(max(abs(w), min(self.pivot_w_min, abs(e) * self.hz)), w)

    def send(self, v, w):
        self.cmd = (v, w)
        t = Twist()
        t.linear.x, t.angular.z = float(v), float(w)
        self.cmd_pub.publish(t)

    def gap_ahead(self, path, i):
        '''The nearest peer on our path ahead of sample i: (name, metres along the path),
        or None.'''
        best, now = None, self.now()
        for peer, (px, py, t) in self.peer_pose.items():
            if now - t > 1.0:
                continue
            j, d = path.nearest(px, py)
            if d > self.gap_lateral:
                continue                                 # beside us, on the other lane, parked
            ahead = float(path.s[j] - path.s[i])
            if path.cyclic:
                ahead %= path.length
            if 0.0 < ahead < self.gap_lookahead and (best is None or ahead < best[1]):
                best = (peer, ahead)
        return best

    def go_idle(self, why):
        if self.state != 'IDLE':
            self.get_logger().info(f'IDLE: {why}')
        if why.startswith(('no tag fix', 'motors off')):  # lost, or no motors: calibration off
            self.cal_pending, self.cal, self.cal_deferred = False, None, False
        self.state, self.legs, self.leg, self.dock_next = 'IDLE', [], None, None
        for lock in self.locks.values():
            if lock.state == 'wait':
                lock.set('free')                         # not waiting any more (go: freed on leaving)
        self.send(0.0, 0.0)
        self.zeros_left = 5
        self.publish_state()

    # ---------------------------------------------------------------- outputs

    def publish_state(self):
        lane = f' lane={self.leg.name}' if self.leg is not None and self.leg.kind == 'lane' else ''
        self.state_pub.publish(String(data=f'carpet {self.state}{lane} speed={self.speed_name}'))
        self.publish_route()

    def path_msg(self, path, step=0.02):
        m = PathMsg()
        m.header.frame_id = 'map'
        m.header.stamp = self.get_clock().now().to_msg()
        k = max(1, int(round(step / 0.005)))
        idx = list(range(0, len(path.x), k)) + [len(path.x) - 1]
        for i in idx:
            ps = PoseStamped()
            ps.header.frame_id = 'map'
            ps.pose.position.x, ps.pose.position.y = float(path.x[i]), float(path.y[i])
            ps.pose.orientation.z = math.sin(float(path.yaw[i]) / 2)
            ps.pose.orientation.w = math.cos(float(path.yaw[i]) / 2)
            m.poses.append(ps)
        return m

    def publish_route(self):
        '''The paths still ahead (the current leg and the queued ones), as one Path.'''
        m = PathMsg()
        m.header.frame_id = 'map'
        m.header.stamp = self.get_clock().now().to_msg()
        for leg in ([self.leg] + list(self.legs) if self.state != 'IDLE' else []):
            if leg is not None and leg.path is not None and leg.kind != 'lane':
                m.poses += self.path_msg(leg.path).poses
        self.route_pub.publish(m)

    def publish_map_odom(self):
        '''map -> odom: odom is rosrider_node's frame, the wheels' odometry. With the IMU
        the fusion's correction is to GyroOdom's frame: map -> odom is then the fused
        pose at the last wheel step composed with the inverse of the wheels' pose there.'''
        if self.tf_pub is None or self.T_mo is None or self.odom_stamp is None:
            return
        T = self.T_mo
        if self.gyro is not None and self.wheel_hist and self.fusion.odom_hist:
            t, wheels = self.wheel_hist[-1]
            T = compose(compose(self.T_mo, self.fusion.odom_at(t)), inverse(wheels))
        stamp = Time(nanoseconds=int((self.odom_stamp + self.tf_future) * 1e9)).to_msg()
        self.tf_pub.sendTransform(map_odom_tf(T, stamp, self.odom_frame))

    def publish_pose(self, pose):
        m = PoseStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'map'
        m.pose.position.x, m.pose.position.y = pose[0], pose[1]
        m.pose.orientation.z, m.pose.orientation.w = math.sin(pose[2] / 2), math.cos(pose[2] / 2)
        self.pose_pub.publish(m)

    def publish_zone(self, pose):
        zone = 'road'
        zones = self.track.get('zones', {})
        for name in (n for n in ('junction', 'spur', 'dock') if n in zones):
            (x0, y0), (x1, y1) = zones[name]
            if x0 <= pose[0] <= x1 and y0 <= pose[1] <= y1:
                zone = name
                break
        if zone != self.zone:
            self.zone = zone
            self.zone_pub.publish(String(data=zone))


def main(args=None):
    rclpy.init(args=args)
    node = CarpetDriver()
    ex = executor_for(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():                                   # after Ctrl-C the context is gone
            node.send(0.0, 0.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
