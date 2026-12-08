#!/usr/bin/env python3
"""Draw AprilTag detections on the camera image in a local OpenCV window.

Runs on the laptop instead of apriltag_overlay.py + rqt_image_view: it takes the
camera's JPEG stream and /detections, and does all the drawing here, so the robot
only sends what it already publishes.

    ros2 run rosrider_image apriltag_viewer.py [image_topic] [detections_topic]
    defaults: /camera/image_raw/compressed /detections

Keys: q / Esc quit, s saves the current frame to the working directory.

The node sends nothing: no /rosout, no parameter services, no type description
service, and its /parameter_events publisher is replaced by a no-op.
"""

import sys
import time
from collections import deque

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.utilities import remove_ros_args
from apriltag_msgs.msg import AprilTagDetectionArray
from sensor_msgs.msg import CompressedImage

GREEN = (0, 255, 0)
RED = (0, 0, 255)
STALE_S = 0.5   # show the plain image when no detections arrived for this long
MATCH_S = 0.1   # use the newest image at most this much older than the detections


class _NullPublisher:
    """Stands in for rclpy's /parameter_events publisher, which has no off switch."""

    def publish(self, msg):
        pass


class SilentNode(Node):
    """A node that never publishes anything it did not create on purpose."""

    def __init__(self, name):
        super().__init__(
            name,
            enable_rosout=False,
            start_parameter_services=False,
            parameter_overrides=[
                Parameter('start_type_description_service', Parameter.Type.BOOL, False)],
        )

    def create_publisher(self, msg_type, topic, *args, **kwargs):
        if topic == '/parameter_events':
            return _NullPublisher()  # rclpy would announce use_sim_time on it at startup
        return super().create_publisher(msg_type, topic, *args, **kwargs)


def stamp_s(header):
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def draw_detections(img, detections):
    for det in detections:
        c = np.array([[p.x, p.y] for p in det.corners], dtype=np.float64)
        pts = c.round().astype(np.int32)
        cv2.polylines(img, [pts], True, GREEN, 2, cv2.LINE_AA)

        # Label above the highest corner, whichever way the tag is turned
        top = pts[np.argmin(pts[:, 1])]
        cv2.putText(img, f'ID {det.id}', (int(top[0]), int(top[1]) - 8),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, GREEN, 2, cv2.LINE_AA)

        # Arrow from the centre toward the middle of the tag's right edge (corners 1-2),
        # i.e. the tag's x axis as it appears in the image
        centre = c.mean(axis=0)
        right_mid = (c[1] + c[2]) / 2
        tip = centre + 1.2 * (right_mid - centre)
        ctr = tuple(int(v) for v in centre.round())
        cv2.circle(img, ctr, 4, RED, -1, cv2.LINE_AA)
        cv2.arrowedLine(img, ctr, tuple(int(v) for v in tip.round()), RED, 2,
                        cv2.LINE_AA, tipLength=0.3)


class AprilTagViewer(SilentNode):
    def __init__(self, image_topic, detections_topic):
        super().__init__('apriltag_viewer')
        self.image_topic = image_topic
        self.images = deque(maxlen=30)       # recent JPEG frames, ~1.5 s at 20 Hz
        self.detections = deque(maxlen=10)   # detection arrays not yet drawn

        # Best effort: a lost frame is skipped instead of being resent over Wi-Fi
        self.create_subscription(CompressedImage, image_topic,
                                 lambda m: self.images.append(m), qos_profile_sensor_data)
        self.create_subscription(AprilTagDetectionArray, detections_topic,
                                 lambda m: self.detections.append(m),
                                 qos_profile_sensor_data)
        self.get_logger().info(f'Viewing {image_topic} with {detections_topic}')

    def frame_for(self, t):
        """Newest buffered image taken at or before t, if it is close enough."""
        for msg in reversed(self.images):
            dt = t - stamp_s(msg.header)
            if dt >= -1e-6:
                return msg if dt <= MATCH_S else None
        return None


def decode(msg):
    return cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)


def main():
    args = remove_ros_args(sys.argv)[1:]
    image_topic = args[0] if len(args) > 0 else '/camera/image_raw/compressed'
    detections_topic = args[1] if len(args) > 1 else '/detections'

    rclpy.init()
    node = AprilTagViewer(image_topic, detections_topic)

    win = 'apriltag viewer'
    cv2.namedWindow(win, cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO)
    waiting = np.zeros((400, 640, 3), np.uint8)
    cv2.putText(waiting, f'waiting for {image_topic}', (20, 200),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (200, 200, 200), 1, cv2.LINE_AA)
    cv2.imshow(win, waiting)

    frame = None            # last image shown, kept for saving
    shown_stamp = None      # header stamp of that image
    last_det_wall = 0.0     # wall time the last detections arrived
    tags = 0
    frames, last_rate = 0, time.monotonic()

    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.01)
            show = None

            # Draw each detection array on the image it was computed from
            while node.detections:
                det = node.detections.popleft()
                last_det_wall = time.monotonic()
                src = node.frame_for(stamp_s(det.header))
                if src is None:
                    continue
                img = decode(src)
                if img is None:
                    continue
                draw_detections(img, det.detections)
                show, shown_stamp, tags = img, stamp_s(src.header), len(det.detections)

            # Detector quiet: keep the picture live without tags
            if (show is None and node.images
                    and time.monotonic() - last_det_wall > STALE_S):
                src = node.images[-1]
                if stamp_s(src.header) != shown_stamp:
                    img = decode(src)
                    if img is not None:
                        show, shown_stamp, tags = img, stamp_s(src.header), None

            if show is not None:
                if frame is None:
                    cv2.resizeWindow(win, show.shape[1], show.shape[0])  # start at 1:1
                frame = show
                frames += 1
                cv2.imshow(win, frame)

            now = time.monotonic()
            if now - last_rate >= 1.0:
                info = 'no detections' if tags is None else f'{tags} tags'
                cv2.setWindowTitle(win, f'{image_topic}  {frames / (now - last_rate):.1f} fps  {info}')
                frames, last_rate = 0, now

            key = cv2.waitKey(1) & 0xFF
            if key in (ord('q'), 27):
                break
            if key == ord('s') and frame is not None:
                name = time.strftime('apriltag_%Y%m%d_%H%M%S.png')
                cv2.imwrite(name, frame)
                node.get_logger().info(f'saved {name}')
            if cv2.getWindowProperty(win, cv2.WND_PROP_VISIBLE) < 1:
                break  # window closed with the mouse
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
