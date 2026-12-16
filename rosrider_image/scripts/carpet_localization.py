#!/usr/bin/env python3
'''
Copyright (c) 2026 Acada Robotics and Can Altineller

carpet_localization.py - the robot's pose on an AprilTag floor: the printed carpet
(rosrider_image/floor/make_floor.py) or the mat, by the grid parameters below.

The carpet is a grid of nx x ny cells of `pitch` m. The tag in cell (i, j) has id
j * nx + i, and its centre is at x = i * pitch, y = -j * pitch in the carpet frame
(origin at the centre of tag 0, x along i, y against j, z up). Every tag is printed
the same way up: the top of the tag points to +y. Ids nx * ny and above are not
carpet tags (cards are 500 and up) and are ignored.

Each frame, the corners of every carpet tag in /detections are fitted together: the
robot's x, y and yaw on the floor (base frame on the floor, level) are found that make
the camera, at its mounting from TF, see the corners where apriltag found them. Many
tags give one tight fit, a single tag still gives a pose. No per-tag pose and no tag
size parameter is used, so apriltag's `size` does not matter here.

The corners are used as apriltag found them, with camera_info's P (or K): on gazebo's
rectified image, and on the robot's raw image as apriltag_ros does (its pnp uses fx, fy,
cx, cy only), which places the tags right. With undistort_corners true, the corners are
first undistorted with camera_info's distortion_model (equidistant or plumb_bob) and d,
the corners alone, not the image; that does nothing where d is all zero.

The fit is a small Gauss-Newton over (x, y, yaw) with the exact Jacobian and Huber
weights (huber_px), from the last pose if it is fresh, else from solvePnP's solutions;
written out instead of scipy's least_squares, the same answer for about a quarter less
CPU. The camera mount is read from TF once, then /tf is no longer taken (~60 Hz of
odom, map and tag frames): together, half the node's CPU.

Publishes geometry_msgs/PoseWithCovarianceStamped on `pose_topic`, in `frame_id`,
stamped with the image's time; the covariance comes from the fit.
'''

import cv2
import numpy as np
import rclpy
from apriltag_msgs.msg import AprilTagDetectionArray
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node
from rclpy.time import Time
from scipy.spatial.transform import Rotation as R
from sensor_msgs.msg import CameraInfo
from tf2_ros import Buffer, TransformException, TransformListener

from events_executor import executor_for

# Corners of a tag in its own printed frame (x to the tag's right, y to its top, in
# units of half the black square), in the order apriltag reports them.
CORNERS = np.array([[-1.0, -1.0], [1.0, -1.0], [1.0, 1.0], [-1.0, 1.0]])


class Fit:
    '''The result of CarpetLocalization.fit: pose x, Huber cost, weighted Jacobian jac.'''

    def __init__(self, x, cost, jac):
        self.x, self.cost, self.jac = x, cost, jac


def planar(x, y, yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    T = np.eye(4)
    T[:2, :2] = [[c, -s], [s, c]]
    T[:2, 3] = [x, y]
    return T


class CarpetLocalization(Node):

    def __init__(self):
        super().__init__('carpet_localization')
        p = self.declare_parameter
        self.nx = p('nx', 21).value
        self.ny = p('ny', 11).value
        self.pitch = p('pitch', 0.25).value              # m between tag centres
        self.tag = p('tag_size', 0.10).value             # m, edge of the black square
        self.base_frame = p('base_frame', 'base_footprint').value
        self.frame_id = p('frame_id', 'map').value       # the carpet frame
        self.min_margin = p('min_decision_margin', 20.0).value
        self.max_rms = p('max_rms_px', 3.0).value        # reject fits worse than this
        self.huber_px = p('huber_px', 1.5).value
        self.fit_tol = p('fit_tol', 1e-5).value          # m and rad: the fit's last step
        self.px_sigma = p('pixel_sigma', 1.0).value      # floor on the corner noise
        self.reuse_sec = p('reuse_sec', 0.5).value       # start from the last pose if newer
        pose_topic = p('pose_topic', 'carpet_pose').value
        self.undistort_on = p('undistort_corners', False).value

        self.K, self.undistort = None, None
        self.T_base_cam = {}                             # camera frame -> 4x4, static
        self.last = None                                 # (Time, np.array([x, y, yaw]))

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(CameraInfo, 'camera_info', self.info_cb, 10)
        # depth 1: always the newest frame; a backlog would make every pose late
        self.create_subscription(AprilTagDetectionArray, 'detections', self.detections_cb, 1)
        self.pub = self.create_publisher(PoseWithCovarianceStamped, pose_topic, 10)
        self.get_logger().info(
            f'carpet {self.nx} x {self.ny}, pitch {self.pitch} m, tag {self.tag} m, '
            f'{self.base_frame} in {self.frame_id} -> {pose_topic}')

    def info_cb(self, msg):
        P = np.array(msg.p).reshape(3, 4)
        self.K = P[:, :3].copy() if P[0, 0] > 0 else np.array(msg.k).reshape(3, 3)
        # a raw image: undistort the corners into P (the fit then works as on a rectified one)
        d = np.array(msg.d, float)
        if self.undistort_on and d.size and np.any(d != 0.0):
            self.undistort = (msg.distortion_model, np.array(msg.k).reshape(3, 3), d,
                              np.array(msg.r).reshape(3, 3))
        else:
            self.undistort = None

    def undistorted(self, U):
        '''Corner pixels (n x 2) of a raw image -> pixels of the rectified (P) image.'''
        if self.undistort is None:
            return U
        model, K, d, Rr = self.undistort
        pts = U.reshape(-1, 1, 2)
        if model == 'equidistant':
            out = cv2.fisheye.undistortPoints(pts, K, d[:4], R=Rr, P=self.K)
        else:
            out = cv2.undistortPoints(pts, K, d, R=Rr, P=self.K)
        return out.reshape(-1, 2)

    def camera_mount(self, frame):
        if frame not in self.T_base_cam:
            try:
                t = self.tf_buffer.lookup_transform(self.base_frame, frame, Time())
            except TransformException as e:
                self.get_logger().warn(f'no TF {self.base_frame} <- {frame} yet: {e}',
                                       throttle_duration_sec=5.0)
                return None
            q, v = t.transform.rotation, t.transform.translation
            T = np.eye(4)
            T[:3, :3] = R.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
            T[:3, 3] = [v.x, v.y, v.z]
            self.T_base_cam[frame] = T
            # the mount is static: stop taking /tf (~60 Hz of odom, map and tag frames)
            if self.tf_listener is not None:
                self.tf_listener.unregister()
                self.tf_listener = None
        return self.T_base_cam[frame]

    def tag_corners(self, tag_id):
        i, j = tag_id % self.nx, tag_id // self.nx
        c = np.array([i * self.pitch, -j * self.pitch])
        return np.c_[c + CORNERS * self.tag / 2, np.zeros(4)]

    def project(self, pose, T_base_cam, W):
        T_w_cam = planar(*pose) @ T_base_cam
        Xc = (W - T_w_cam[:3, 3]) @ T_w_cam[:3, :3]      # world -> camera
        uv = Xc @ self.K.T
        return uv[:, :2] / uv[:, 2:3], Xc[:, 2]

    def residual(self, pose, T_base_cam, W, U):
        uv, z = self.project(pose, T_base_cam, W)
        r = (uv - U).ravel()
        if np.any(z <= 0):                               # behind the camera: push away
            r = r + 1e3
        return r

    def jacobian(self, pose, T_base_cam, W):
        '''Residuals' derivative (2n x 3) by x, y, yaw, and the camera depths z.'''
        x, y, yaw = pose
        c, s = np.cos(yaw), np.sin(yaw)
        Rbc, tbc = T_base_cam[:3, :3], T_base_cam[:3, 3]
        dx, dy = W[:, 0] - x, W[:, 1] - y
        Q = np.c_[c * dx + s * dy, -s * dx + c * dy, W[:, 2]]   # the points in base
        Xc = (Q - tbc) @ Rbc                                     # in the camera
        dQ = np.zeros((len(W), 3, 3))                            # dQ / d(x, y, yaw)
        dQ[:, 0, 0], dQ[:, 1, 0] = -c, s
        dQ[:, 0, 1], dQ[:, 1, 1] = -s, -c
        dQ[:, 0, 2], dQ[:, 1, 2] = Q[:, 1], -Q[:, 0]
        dXc = np.einsum('ji,njk->nik', Rbc, dQ)
        h = Xc @ self.K.T
        dh = np.einsum('ij,njk->nik', self.K, dXc)
        z = h[:, 2:3]
        J = (dh[:, :2, :] * z[:, :, None] - h[:, :2, None] * dh[:, 2:3, :]) / (z * z)[:, :, None]
        return J.reshape(-1, 3), Xc[:, 2]

    def huber(self, r):
        '''Huber cost (as scipy's loss='huber' with f_scale huber_px) and IRLS weights.'''
        f, a = self.huber_px, np.abs(r)
        cost = 0.5 * float(np.sum(np.where(a <= f, a * a, 2 * f * a - f * f)))
        return cost, np.where(a <= f, 1.0, f / np.maximum(a, 1e-12))

    def fit(self, guess, T_base_cam, W, U):
        '''Gauss-Newton with Huber weights (IRLS) on the corner pixels. The corners are
        off by several px (the lens is not modelled), so most are past huber_px and the
        plain step converges slowly: each step is also tried 2.5x as long, the cheaper wins.
        Stops when a step is under fit_tol (m and rad).'''
        pose = np.array(guess, float)
        r = self.residual(pose, T_base_cam, W, U)
        cost, w = self.huber(r)
        for _ in range(40):
            J, _ = self.jacobian(pose, T_base_cam, W)
            Jw = J * w[:, None]
            try:
                d = -np.linalg.solve(J.T @ Jw + 1e-9 * np.eye(3), Jw.T @ r)
            except np.linalg.LinAlgError:
                break
            best = None
            for t in (2.5, 1.0, 0.5, 0.25, 0.125):
                r1 = self.residual(pose + t * d, T_base_cam, W, U)
                c1, w1 = self.huber(r1)
                if c1 < cost and (best is None or c1 < best[1]):
                    best = (t * d, c1, r1, w1)
                elif best is not None:
                    break
            if best is None:
                break
            step, cost, r, w = best
            pose = pose + step
            if np.max(np.abs(step)) < self.fit_tol:
                break
        J, _ = self.jacobian(pose, T_base_cam, W)
        return Fit(pose, cost, J * np.sqrt(w)[:, None])

    def rms(self, pose, T_base_cam, W, U):
        return float(np.sqrt(np.mean(self.residual(pose, T_base_cam, W, U) ** 2)))

    def initial_guesses(self, T_base_cam, pnp):
        guesses = []
        ok, rvecs, tvecs, _ = pnp
        for rv, tv in zip(rvecs, tvecs) if ok else ():
            T_cam_w = np.eye(4)
            T_cam_w[:3, :3] = cv2.Rodrigues(rv)[0]
            T_cam_w[:3, 3] = tv.ravel()
            T_w_base = np.linalg.inv(T_cam_w) @ np.linalg.inv(T_base_cam)
            yaw = np.arctan2(T_w_base[1, 0], T_w_base[0, 0])
            guesses.append(np.array([T_w_base[0, 3], T_w_base[1, 3], yaw]))
        return guesses

    def detections_cb(self, msg):
        if self.K is None:
            return
        T_base_cam = self.camera_mount(msg.header.frame_id)
        if T_base_cam is None:
            return
        W, U, ids = [], [], []
        for d in msg.detections:
            if d.id >= self.nx * self.ny or d.hamming > 0 or d.decision_margin < self.min_margin:
                continue
            W.append(self.tag_corners(d.id))
            U.append([[c.x, c.y] for c in d.corners])
            ids.append(d.id)
        if not ids:
            return
        W, U = np.vstack(W), self.undistorted(np.array(U, float).reshape(-1, 2))
        stamp = Time.from_msg(msg.header.stamp)

        # From the last pose, if it is fresh: a few steps away from the answer, where pnp's
        # two solutions (the lens not modelled) are far and cost ~20 x the work. Only when
        # there is none, or its fit is rejected, try pnp's solutions too.
        best, rms = None, None
        if self.last and (stamp - self.last[0]).nanoseconds * 1e-9 < self.reuse_sec:
            best = self.fit(self.last[1], T_base_cam, W, U)
            rms = self.rms(best.x, T_base_cam, W, U)
        if best is None or rms > self.max_rms:
            pnp = cv2.solvePnPGeneric(W, U, self.K, None, flags=cv2.SOLVEPNP_IPPE)
            for g in self.initial_guesses(T_base_cam, pnp):
                r = self.fit(g, T_base_cam, W, U)
                if best is None or r.cost < best.cost:
                    best = r
            if best is None:
                return
            rms = self.rms(best.x, T_base_cam, W, U)
        res = self.residual(best.x, T_base_cam, W, U)
        if rms > self.max_rms:
            self.get_logger().warn(f'fit rejected: rms {rms:.1f} px, tags {ids}',
                                   throttle_duration_sec=2.0)
            return
        x, y, yaw = best.x
        yaw = (yaw + np.pi) % (2 * np.pi) - np.pi
        self.last = (stamp, np.array([x, y, yaw]))

        dof = max(res.size - 3, 1)
        s2 = max(float(res @ res) / dof, self.px_sigma ** 2)
        J = best.jac
        try:
            C = np.linalg.inv(J.T @ J) * s2
        except np.linalg.LinAlgError:
            return
        cov = np.zeros((6, 6))
        cov[np.ix_([0, 1, 5], [0, 1, 5])] = C
        # z, roll, pitch: on the flat carpet these are known (0), not unknown; a large
        # value here makes rviz draw a huge ellipsoid and orientation discs
        cov[2, 2] = cov[3, 3] = cov[4, 4] = 1e-6

        out = PoseWithCovarianceStamped()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.frame_id
        out.pose.pose.position.x = float(x)
        out.pose.pose.position.y = float(y)
        q = R.from_euler('z', yaw).as_quat()
        o = out.pose.pose.orientation
        o.x, o.y, o.z, o.w = (float(v) for v in q)
        out.pose.covariance = cov.ravel().tolist()
        self.pub.publish(out)
        self.get_logger().debug(f'x {x:.3f} y {y:.3f} yaw {np.degrees(yaw):.1f} '
                                f'rms {rms:.2f} px, {len(ids)} tags')


def main(args=None):
    rclpy.init(args=args)
    node = CarpetLocalization()
    ex = executor_for(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
