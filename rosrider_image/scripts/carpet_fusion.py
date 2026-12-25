#!/usr/bin/env python3
'''
Copyright (c) 2026 Acada Robotics and Can Altineller

carpet_fusion.py - the robot's pose on the floor: tag fixes and odometry, fused.

A module, not a node: carpet_driver.py imports it (from the same directory). Input:
carpet_localization's tag fixes (carpet_pose, stamped with the image's time) and
odometry (the wheels, an EKF's output or gazebo's true pose). Output: the fused pose in
the floor's frame map, and map -> odom.

How: pose = T_mo o odometry, where T_mo (map <- odom) is the correction. Each tag fix is
compared with where odometry put the robot at the image's time (odometry is kept for a
few seconds for this); the pose is pulled fix_alpha of the way to the fix and T_mo set
from that. Fixes more than fix_reject_m off are ignored as outliers, unless
fix_reject_max come in a row (then the robot really is there: taken whole). The first
fix is taken whole. Between fixes odometry carries the pose; for "now" it is pushed on
by the robot's speed and turn rate for up to 0.2 s past the latest odometry.

Odometry can be the wheels' own, or GyroOdom's: the wheels' distance laid along the
IMU's heading. The wheels count turns wrong (BASE_WIDTH, scrub); the gyro does not.
The heading comes from the change in the IMU's yaw only, so a yaw that is not absolute
(no magnetometer) does not matter; an absolute one (with mag) would be a separate
heading correction, like the tag fixes, and is not used here.
'''
import collections
import math

from geometry_msgs.msg import TransformStamped


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2]))


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2])


def hist_at(hist, t):
    '''Pose at time t from a history of (t, (x, y, yaw)), interpolated; the oldest or
    newest outside it; None if empty.'''
    if not hist:
        return None
    if t <= hist[0][0]:
        return hist[0][1]
    for (t0, a), (t1, b) in zip(reversed(list(hist)[:-1]), reversed(list(hist)[1:])):
        if t0 <= t <= t1:
            f = (t - t0) / max(t1 - t0, 1e-9)
            return (a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]),
                    wrap(a[2] + f * wrap(b[2] - a[2])))
    return hist[-1][1]


class GyroOdom:
    '''Odometry from the wheels' distance and the IMU's heading.

    add_imu at the IMU's rate (25 Hz): its yaw (the filter's orientation, or None to
    integrate the gyro's rate) and the gyro's turn rate, stamped on the Pi's clock.
    add_wheels at the wheels' rate (20 Hz): the wheels' odometry pose; returns this
    odometry's pose at that time. Each wheel step's distance is laid along the heading
    half way through the step; the heading turns by the IMU's yaw change over the step.
    The frame starts on the wheels' (same pose at the first step).

    Without IMU data for timeout_sec (none yet, or it stopped) a step turns by the
    wheels' own yaw change instead: the robot never goes blind. stale says which.'''

    def __init__(self, timeout_sec=0.5, history=200):
        self.timeout = timeout_sec
        self.imu = collections.deque(maxlen=history)     # (t, yaw, unwrapped)
        self.w = 0.0                                      # gyro's turn rate, last
        self.t_imu = None
        self.wheel_last = None                            # (t, (x, y, yaw)) last wheel step
        self.pose_now = None                              # this odometry's pose, last step
        self.stale = True

    def add_imu(self, t, yaw, w):
        '''yaw: the IMU's yaw (rad, any offset) or None: integrate w.'''
        if self.imu and t <= self.imu[-1][0]:
            return                                        # out of order or repeated
        if not self.imu:
            u = yaw if yaw is not None else 0.0
        elif yaw is None:
            u = self.imu[-1][1] + 0.5 * (self.w + w) * (t - self.imu[-1][0])
        else:
            u = self.imu[-1][1] + wrap(yaw - wrap(self.imu[-1][1]))
        self.imu.append((t, u))
        self.w, self.t_imu = w, t

    def yaw_at(self, t):
        '''The IMU's unwrapped yaw at t; past the newest carried on by its rate (up to
        timeout_sec); None before the oldest or without fresh data.'''
        h = self.imu
        if not h or t < h[0][0] or t - h[-1][0] > self.timeout:
            return None
        if t >= h[-1][0]:
            return h[-1][1] + self.w * (t - h[-1][0])
        for (t0, a), (t1, b) in zip(reversed(list(h)[:-1]), reversed(list(h)[1:])):
            if t0 <= t <= t1:
                return a + (t - t0) / max(t1 - t0, 1e-9) * (b - a)
        return None

    def fresh(self, now):
        return self.t_imu is not None and now - self.t_imu <= self.timeout

    def add_wheels(self, t, wheel):
        if self.wheel_last is None or t <= self.wheel_last[0]:
            if self.wheel_last is None:
                self.pose_now = wheel
            self.wheel_last = (t, wheel)
            return self.pose_now
        t0, w0 = self.wheel_last
        dx, dy = wheel[0] - w0[0], wheel[1] - w0[1]
        ds = math.hypot(dx, dy)
        mid = w0[2] + wrap(wheel[2] - w0[2]) / 2         # the wheels' heading, half way
        if dx * math.cos(mid) + dy * math.sin(mid) < 0:
            ds = -ds                                     # backwards
        g0, g1 = self.yaw_at(t0), self.yaw_at(t)
        self.stale = g0 is None or g1 is None
        dyaw = wrap(wheel[2] - w0[2]) if self.stale else g1 - g0
        x, y, yaw = self.pose_now
        h = yaw + dyaw / 2
        self.pose_now = (x + ds * math.cos(h), y + ds * math.sin(h), wrap(yaw + dyaw))
        self.wheel_last = (t, wheel)
        return self.pose_now


class GyroCheck:
    '''Is the gyro at rest when the robot is? An IMU whose zero was taken while it was being
    moved reports a turn that is not there, and GyroOdom then turns the pose all the time.

    add_wheels and add_imu as for GyroOdom, with the wheels' own speeds. Once the wheels have
    stood for settle_sec, rate is the turn rate (rad/s) the IMU shows over the last window_sec:
    the larger of the gyro's mean and the drift of its yaw (yaw None: the gyro's alone). It
    keeps the last measurement while the robot drives; None until the first one. Somebody
    turning the robot by hand shows up too, and is gone window_sec after they stop.'''

    def __init__(self, settle_sec=0.5, window_sec=1.0):
        self.settle, self.window = settle_sec, window_sec
        self.still_since = None
        self.samples = collections.deque()               # (t, yaw or None, w), standing
        self.rate = None

    def add_wheels(self, t, v, w):
        if abs(v) > 0.01 or abs(w) > 0.05:
            self.still_since = None
            self.samples.clear()
        elif self.still_since is None:
            self.still_since = t

    def add_imu(self, t, yaw, w):
        if self.still_since is None or t < self.still_since + self.settle:
            return
        s = self.samples
        if s and (t <= s[-1][0] or t - s[-1][0] > self.window / 2):
            s.clear()                                    # the clock jumped, or data was missing
        s.append((t, yaw, w))
        while t - s[0][0] > self.window:
            s.popleft()
        span = t - s[0][0]
        if span < 0.8 * self.window:
            return
        rate = sum(x[2] for x in s) / len(s)
        if yaw is not None and s[0][1] is not None:
            drift = wrap(yaw - s[0][1]) / span
            rate = drift if abs(drift) > abs(rate) else rate
        self.rate = rate


class Fusion:
    '''map <- odom correction from tag fixes, odometry in between. Poses are (x, y, yaw).'''

    def __init__(self, alpha=0.5, reject_m=0.3, reject_max=5, history=200):
        self.alpha, self.reject_m, self.reject_max = alpha, reject_m, reject_max
        self.odom_hist = collections.deque(maxlen=history)    # (t, (x, y, yaw))
        self.T_mo = None
        self.rejects = 0

    def add_odom(self, t, pose):
        self.odom_hist.append((t, pose))

    def odom_at(self, t):
        '''Odometry at time t, interpolated; the oldest or newest outside the history.'''
        return hist_at(self.odom_hist, t)

    def set_pose(self, pose):
        '''Take pose as where the robot is now (e.g. parked, before any tag fix).'''
        self.T_mo = compose(pose, inverse(self.odom_hist[-1][1]))

    def add_fix(self, t, fix):
        '''A tag fix (x, y, yaw) at time t. Returns (accepted, metres off, odometry at t);
        (False, None, None) before any odometry.'''
        od = self.odom_at(t)
        if od is None:
            return False, None, None
        off = None
        if self.T_mo is not None:
            cur = compose(self.T_mo, od)                 # our pose at the fix's time
            off = math.hypot(fix[0] - cur[0], fix[1] - cur[1])
            if off > self.reject_m and self.rejects < self.reject_max:
                self.rejects += 1
                return False, off, od
            a = self.alpha if off <= self.reject_m else 1.0
            fix = (cur[0] + a * (fix[0] - cur[0]), cur[1] + a * (fix[1] - cur[1]),
                   wrap(cur[2] + a * wrap(fix[2] - cur[2])))
        self.rejects = 0
        self.T_mo = compose(fix, inverse(od))
        return True, off, od

    def pose(self, now, v=0.0, w=0.0, max_push=0.2):
        '''Fused pose at time now: correction o latest odometry, pushed on by (v, w).'''
        if self.T_mo is None or not self.odom_hist:
            return None
        t, od = self.odom_hist[-1]
        dt = min(max(now - t, 0.0), max_push)
        od = compose(od, (v * dt * math.cos(w * dt / 2), v * dt * math.sin(w * dt / 2), w * dt))
        return compose(self.T_mo, od)


def map_odom_tf(T_mo, stamp, odom_frame, map_frame='map'):
    t = TransformStamped()
    t.header.stamp = stamp
    t.header.frame_id, t.child_frame_id = map_frame, odom_frame
    t.transform.translation.x, t.transform.translation.y = T_mo[0], T_mo[1]
    t.transform.rotation.z = math.sin(T_mo[2] / 2)
    t.transform.rotation.w = math.cos(T_mo[2] / 2)
    return t
