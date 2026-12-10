#!/usr/bin/env python3
"""
ROS 2 Grid-Based Localization Node using AprilTags.

Calculates the robot's global 2D pose (X, Y, Yaw) relative to a grid of
floor-mounted AprilTags using weighted multi-tag fusion.

"""

import threading
import time

import numpy as np
import rclpy
import rclpy.duration
import rclpy.time
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile
from scipy.spatial.transform import Rotation as R
from tf2_msgs.msg import TFMessage
from tf2_ros import (
    Buffer,
    ConnectivityException,
    ExtrapolationException,
    LookupException,
)


class GridLocalizationNode(Node):

    def __init__(self):
        super().__init__('grid_localization_node')

        # Grid layout
        self.declare_parameter('grid_spacing_x', 0.25)   # metres between rows in X
        self.declare_parameter('grid_spacing_y', 0.25)   # metres between cols in Y
        self.declare_parameter('grid_rows', 16)
        self.declare_parameter('grid_cols', 4)

        # Frame / TF settings
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('tag_prefix', 'tag36h11:')
        self.declare_parameter('map_frame', 'odom')

        # Noise filtering
        self.declare_parameter('max_detection_distance', 2.2)
        self.declare_parameter('distance_weight_power', 2.0)
        self.declare_parameter('tilt_threshold_rad', 0.26)    #
        self.declare_parameter('smoothing_alpha', 0.6)        # EMA coefficient

        # Staleness watchdog
        self.declare_parameter('stale_timeout_sec', 1.0)

        # Retrieve all values once
        self.grid_spacing_x   = self.get_parameter('grid_spacing_x').value
        self.grid_spacing_y   = self.get_parameter('grid_spacing_y').value
        self.grid_rows        = self.get_parameter('grid_rows').value
        self.grid_cols        = self.get_parameter('grid_cols').value

        self.n_grid_tags      = self.grid_rows * self.grid_cols   # floor tag IDs: 0 to n-1
        self.foreign_seen     = set()                             # non-floor IDs logged

        self.base_frame       = self.get_parameter('base_frame').value
        self.tag_prefix       = self.get_parameter('tag_prefix').value
        self.map_frame        = self.get_parameter('map_frame').value
        self.max_dist         = self.get_parameter('max_detection_distance').value
        self.weight_power     = self.get_parameter('distance_weight_power').value
        self.tilt_threshold   = self.get_parameter('tilt_threshold_rad').value
        self.alpha            = self.get_parameter('smoothing_alpha').value
        self.stale_timeout    = self.get_parameter('stale_timeout_sec').value

        # Internal state (lock protects last_pose / last_valid_time)
        self._lock            = threading.Lock()
        self.last_pose        = None   # np.array([x, y, yaw])
        self.last_valid_time  = None   # rclpy.time.Time

        # TF
        # Only camera -> base_link is looked up, and it is static: fill the buffer from /tf_static
        # alone. A TransformListener would also deserialize every /tf message a second time
        # (tags, odom, wheels: ~60 msgs/s) next to tf_callback's own /tf subscription.
        self.tf_buffer   = Buffer()
        self.create_subscription(
            TFMessage, '/tf_static', self._tf_static_callback,
            QoSProfile(depth=100, history=HistoryPolicy.KEEP_LAST,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self._tilt_logged = {}             # tag id -> last time its tilt discard was logged

        # Pub / Sub
        self.subscription = self.create_subscription(
            TFMessage, '/tf', self.tf_callback, 10
        )
        self.pose_pub = self.create_publisher(
            PoseWithCovarianceStamped, '/robot_pose_leveled', 10
        )

        # Watchdog fires at 10 Hz, warns if detections have gone stale
        self.create_timer(0.1, self._watchdog_callback)

        self.get_logger().info(
            f'Grid Localization Node started.\n'
            f'  Grid : {self.grid_rows} rows × {self.grid_cols} cols  '
            f'spacing ({self.grid_spacing_x} m, {self.grid_spacing_y} m)\n'
            f'  Frames: base={self.base_frame}, map={self.map_frame}\n'
            f'  Filter: max_dist={self.max_dist} m, '
            f'tilt_threshold={self.tilt_threshold:.2f} rad\n'
            f'  Floor tag IDs: 0..{self.n_grid_tags - 1} (others ignored)\n'
            f'  EMA alpha={self.alpha}, stale_timeout={self.stale_timeout} s'
        )


    def _get_tag_world_pose(self, tag_id: int):
        """
        Return (world_position, world_yaw) for a tag from its numeric ID.

        Layout: row-major.  row = tag_id % grid_rows, col = tag_id // grid_rows.
        All tags are assumed to be aligned with the world frame (world_yaw = 0).
        If your physical setup has rotated tags, extend this method to return
        a per-ID yaw from a lookup table.

        """
        row = tag_id % self.grid_rows
        col = tag_id // self.grid_rows

        x_world =  row * self.grid_spacing_x
        y_world = -col * self.grid_spacing_y   # negative: grid expands in -Y

        return np.array([x_world, y_world, 0.0]), 0.0   # (position, yaw)

    def _tf_static_callback(self, msg: TFMessage):
        for t in msg.transforms:
            self.tf_buffer.set_transform_static(t, 'tf_static')

    def tf_callback(self, msg: TFMessage) -> None:  # noqa: C901
        x_estimates:   list[float] = []
        y_estimates:   list[float] = []
        yaw_estimates: list[float] = []
        weights:       list[float] = []
        stamps:        list        = []

        # Collect unique tags, keeping the latest transform per tag
        detected_tags: dict[tuple[int, str], object] = {}
        for transform in msg.transforms:
            frame_id = transform.child_frame_id
            if self.tag_prefix not in frame_id:
                continue
            try:
                tag_id = int(frame_id.split(':')[-1])
            except ValueError:
                continue

            # Floor tags only: anything outside the grid (command cards, badges...) never touches the pose
            if not 0 <= tag_id < self.n_grid_tags:
                if tag_id not in self.foreign_seen:
                    self.foreign_seen.add(tag_id)
                    self.get_logger().info(f'Tag {tag_id} is not a floor tag - ignored for localization')
                continue

            key  = (tag_id, frame_id)
            if key not in detected_tags:
                detected_tags[key] = transform
            else:
                # Prefer the later stamp within the same batch
                existing = rclpy.time.Time.from_msg(detected_tags[key].header.stamp)
                incoming = rclpy.time.Time.from_msg(transform.header.stamp)
                if incoming > existing:
                    detected_tags[key] = transform

        # Process each tag
        for (tag_id, tag_frame), tag_tf in detected_tags.items():
            stamp = tag_tf.header.stamp
            cam_frame = tag_tf.header.frame_id
            try:
                # The tag's pose in the camera frame is right here in the message. Only the
                # camera -> base_link part comes from the buffer (static, latest, no waiting).
                # The old exact-timestamp lookup with a timeout blocked this callback, and with
                # it the TF listener on the same executor: the transform it waited for could
                # not arrive, lookups failed silently and the pose dropped out for seconds.
                cb_msg = self.tf_buffer.lookup_transform(cam_frame, self.base_frame, rclpy.time.Time())
                cb_t = cb_msg.transform.translation
                cb_q = cb_msg.transform.rotation
                t_cam_base = np.array([cb_t.x, cb_t.y, cb_t.z])
                r_cam_base = R.from_quat([cb_q.x, cb_q.y, cb_q.z, cb_q.w])

                ct_t = tag_tf.transform.translation
                ct_q = tag_tf.transform.rotation
                t_cam_tag = np.array([ct_t.x, ct_t.y, ct_t.z])
                r_cam_tag = R.from_quat([ct_q.x, ct_q.y, ct_q.z, ct_q.w])

                # Position / orientation of base_link in tag frame
                r_tag_cam   = r_cam_tag.inv()
                r_tag_base  = r_tag_cam * r_cam_base
                t_tag_base  = r_tag_cam.apply(t_cam_base - t_cam_tag)

                # Distance filter
                distance = np.linalg.norm(t_tag_base)
                if distance > self.max_dist:
                    continue

                # Tilt / motion-blur filter
                euler    = r_tag_base.as_euler('zyx', degrees=False)
                yaw_rel  = euler[0]   # robot yaw relative to tag frame
                pitch    = euler[1]
                roll_    = euler[2]

                if abs(pitch) > self.tilt_threshold or abs(roll_) > self.tilt_threshold:
                    # At most every 5 s per tag: a tag seen at an angle is discarded every frame,
                    # and each rclpy log call costs milliseconds (it inspects the caller's source).
                    now_s = time.monotonic()
                    if now_s - self._tilt_logged.get(tag_id, -1e9) > 5.0:
                        self._tilt_logged[tag_id] = now_s
                        self.get_logger().info(
                            f'Tag {tag_id} discarded — tilt: '
                            f'pitch={pitch:.2f} rad, roll={roll_:.2f} rad'
                        )
                    continue

                # 5. Project into world frame
                # t_tag_base is in the tag's LOCAL frame.
                # Rotating it by R_world←tag before adding tag's world position
                # gives the correct world position of base_link.
                # For axis-aligned tags (world_yaw=0) this reduces to the
                # identity rotation, but remains correct for non-zero yaw.
                tag_world_pos, tag_world_yaw = self._get_tag_world_pose(tag_id)
                R_world_tag = R.from_euler('z', tag_world_yaw)

                t_world_base = tag_world_pos + R_world_tag.apply(t_tag_base)

                x_flat = t_world_base[0]
                y_flat = t_world_base[1]

                # For planar motion, world yaw = tag_world_yaw + robot_yaw_in_tag
                # (valid because all rotations are around the shared Z axis)
                world_yaw = tag_world_yaw + yaw_rel

                weight = 1.0 / (distance ** self.weight_power + 1e-4)

                x_estimates.append(x_flat)
                y_estimates.append(y_flat)
                yaw_estimates.append(world_yaw)
                weights.append(weight)
                stamps.append(stamp)

            except (LookupException, ConnectivityException, ExtrapolationException) as e:
                self.get_logger().warn(
                    f'camera -> {self.base_frame} lookup failed ({cam_frame}): {e}',
                    throttle_duration_sec=2.0,
                )

        # Weighted fusion
        if not x_estimates:
            return

        weights_arr  = np.array(weights)
        total_weight = weights_arr.sum()

        avg_x = np.dot(x_estimates, weights_arr) / total_weight
        avg_y = np.dot(y_estimates, weights_arr) / total_weight

        # Circular mean avoids wrap-around artefacts at ±π
        sin_w   = np.dot(np.sin(yaw_estimates), weights_arr)
        cos_w   = np.dot(np.cos(yaw_estimates), weights_arr)
        avg_yaw = np.arctan2(sin_w, cos_w)

        # use the maximum (latest) stamp over all valid detections
        best_stamp = max(stamps, key=lambda s: (s.sec, s.nanosec))

        # EMA smoothing (thread-safe)
        with self._lock:
            if self.last_pose is None:
                self.last_pose = np.array([avg_x, avg_y, avg_yaw])
            else:
                a = self.alpha
                self.last_pose[0] = a * avg_x + (1.0 - a) * self.last_pose[0]
                self.last_pose[1] = a * avg_y + (1.0 - a) * self.last_pose[1]

                # Shortest-path yaw blend to prevent snap-through π boundary
                yaw_diff         = (avg_yaw - self.last_pose[2] + np.pi) % (2.0 * np.pi) - np.pi
                self.last_pose[2] = (self.last_pose[2] + a * yaw_diff + np.pi) % (2.0 * np.pi) - np.pi

            smoothed           = self.last_pose.copy()
            self.last_valid_time = self.get_clock().now()

        # Build covariance
        # Scale inversely with fusion weight so robot_localization EKF can trust it.
        # Tune the numerator empirically for your sensor / environment.
        pos_var = max(0.005 / (total_weight + 1e-6), 1e-4)
        yaw_var = pos_var * 2.0

        # 6×6 row-major [x, y, z, roll, pitch, yaw]
        cov      = np.zeros(36)
        cov[0]   = pos_var    # x
        cov[7]   = pos_var    # y
        cov[35]  = yaw_var    # yaw

        # Publish
        q_flat = R.from_euler('z', smoothed[2]).as_quat()

        out = PoseWithCovarianceStamped()
        out.header.stamp    = best_stamp
        out.header.frame_id = self.map_frame

        out.pose.pose.position.x    = smoothed[0]
        out.pose.pose.position.y    = smoothed[1]
        out.pose.pose.position.z    = 0.0
        out.pose.pose.orientation.x = q_flat[0]
        out.pose.pose.orientation.y = q_flat[1]
        out.pose.pose.orientation.z = q_flat[2]
        out.pose.pose.orientation.w = q_flat[3]
        out.pose.covariance         = cov.tolist()

        self.pose_pub.publish(out)

    # Watchdog

    def _watchdog_callback(self) -> None:
        """
        Warn if no valid tag detection has been received within stale_timeout_sec.
        Extend this to stop publishing or inflate covariance if needed.
        """
        with self._lock:
            if self.last_valid_time is None:
                return
            age_sec = (
                self.get_clock().now() - self.last_valid_time
            ).nanoseconds * 1e-9

        if age_sec > self.stale_timeout:
            self.get_logger().warn(
                f'No valid AprilTag detection for {age_sec:.2f} s — '
                f'pose estimate is stale (timeout={self.stale_timeout} s).',
                throttle_duration_sec=2.0,
            )


# Entry point

def main(args=None):
    rclpy.init(args=args)
    node = GridLocalizationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()