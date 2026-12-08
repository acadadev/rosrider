#!/usr/bin/env python3
"""Show the apriltag_overlay JPEG stream in an OpenCV window (stand-in for rqt_image_view).

Keys: q / Esc quit, s saves the current frame to the working directory.
"""

import time

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage


class AprilTagViewer(Node):
    def __init__(self):
        super().__init__('apriltag_viewer')

        self.declare_parameter('topic', '/apriltag_overlay/compressed')
        self.topic = self.get_parameter('topic').get_parameter_value().string_value

        self.latest = None      # newest message not yet shown
        self.frames = 0         # frames shown since the last rate update

        # Best effort, matching the overlay publisher; only the newest frame matters
        self.create_subscription(CompressedImage, self.topic, self.image_cb, qos_profile_sensor_data)
        self.get_logger().info(f'Viewing {self.topic}')

    def image_cb(self, msg):
        self.latest = msg


def main():
    rclpy.init()
    node = AprilTagViewer()

    win = 'apriltag overlay'
    cv2.namedWindow(win, cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO)
    waiting = np.zeros((400, 640, 3), np.uint8)
    cv2.putText(waiting, f'waiting for {node.topic}', (20, 200),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (200, 200, 200), 1, cv2.LINE_AA)
    cv2.imshow(win, waiting)

    frame = None
    last_rate = time.monotonic()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.01)

            msg, node.latest = node.latest, None
            if msg is not None:
                img = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
                if img is not None:
                    if frame is None:
                        cv2.resizeWindow(win, img.shape[1], img.shape[0])  # start at 1:1
                    frame = img
                    node.frames += 1
                    cv2.imshow(win, frame)

            now = time.monotonic()
            if now - last_rate >= 1.0:
                fps = node.frames / (now - last_rate)
                cv2.setWindowTitle(win, f'{node.topic}  {fps:.1f} fps')
                node.frames, last_rate = 0, now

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
