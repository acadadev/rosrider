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
by the commanded velocity for up to 0.2 s past the latest odometry.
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
        h = self.odom_hist
        if not h:
            return None
        if t <= h[0][0]:
            return h[0][1]
        for (t0, a), (t1, b) in zip(reversed(list(h)[:-1]), reversed(list(h)[1:])):
            if t0 <= t <= t1:
                f = (t - t0) / max(t1 - t0, 1e-9)
                return (a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]),
                        wrap(a[2] + f * wrap(b[2] - a[2])))
        return h[-1][1]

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
