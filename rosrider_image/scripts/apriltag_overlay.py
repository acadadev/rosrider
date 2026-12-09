#!/usr/bin/env python3

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CompressedImage
from apriltag_msgs.msg import AprilTagDetectionArray
from cv_bridge import CvBridge
import cv2
import numpy as np
import math


class AprilTagOverlay(Node):
    def __init__(self):
        super().__init__('apriltag_overlay')
        self.bridge = CvBridge()
        self.latest_msg = None

        self.declare_parameter('image_topic', '/camera/image_raw')
        self.declare_parameter('jpeg_quality', 80)

        image_topic = self.get_parameter('image_topic').get_parameter_value().string_value
        self.jpeg_quality = self.get_parameter('jpeg_quality').get_parameter_value().integer_value

        self.get_logger().info(f'Subscribing to image topic: {image_topic}')

        # Input stays raw: it is local on the Pi, no WiFi involved
        self.image_sub = self.create_subscription(Image, image_topic, self.image_cb, 10)
        self.detections_sub = self.create_subscription(
            AprilTagDetectionArray, '/detections', self.detections_cb, 10)

        # Raw output (kept for local use, only published if someone subscribes)
        self.image_pub = self.create_publisher(Image, '/apriltag_overlay', 10)
        # Compressed output for the laptop, best effort so lost frames don't stall
        self.compressed_pub = self.create_publisher(
            CompressedImage, '/apriltag_overlay/compressed', qos_profile_sensor_data)

    def image_cb(self, msg):
        # Just store the message; convert only when we actually draw
        self.latest_msg = msg

    def detections_cb(self, msg):
        if self.latest_msg is None:
            return

        want_raw = self.image_pub.get_subscription_count() > 0
        want_jpg = self.compressed_pub.get_subscription_count() > 0
        if not (want_raw or want_jpg):
            return  # nobody is watching, save CPU

        src = self.latest_msg
        overlay = self.bridge.imgmsg_to_cv2(src, 'bgr8')  # returns a new array, safe to draw on

        for detection in msg.detections:
            if hasattr(detection, 'corners') and len(detection.corners) == 4:
                corners = np.array([[int(p.x), int(p.y)] for p in detection.corners], dtype=np.int32)

                cv2.polylines(overlay, [corners], True, (0, 255, 0), 2)

                top_left_x, top_left_y = corners[0][0], corners[0][1]
                cv2.putText(overlay, f"ID {detection.id}", (top_left_x, top_left_y - 10),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)

                center_x = int(np.mean(corners[:, 0]))
                center_y = int(np.mean(corners[:, 1]))

                mid_left_x = (corners[0][0] + corners[3][0]) / 2
                mid_left_y = (corners[0][1] + corners[3][1]) / 2
                mid_right_x = (corners[1][0] + corners[2][0]) / 2
                mid_right_y = (corners[1][1] + corners[2][1]) / 2

                yaw = math.atan2(mid_right_y - mid_left_y, mid_right_x - mid_left_x)

                arrow_length = int(np.linalg.norm(corners[0] - corners[1]) * 0.6)
                end_x = int(center_x + arrow_length * math.cos(yaw))
                end_y = int(center_y + arrow_length * math.sin(yaw))

                cv2.circle(overlay, (center_x, center_y), 4, (0, 0, 255), -1)
                cv2.arrowedLine(overlay, (center_x, center_y), (end_x, end_y),
                                (0, 0, 255), 2, tipLength=0.3)

            elif hasattr(detection, 'id'):
                cv2.putText(overlay, f"ID: {detection.id}", (10, 30),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)

        if want_raw:
            overlay_msg = self.bridge.cv2_to_imgmsg(overlay, 'bgr8')
            overlay_msg.header = src.header
            self.image_pub.publish(overlay_msg)

        if want_jpg:
            ok, jpg = cv2.imencode('.jpg', overlay, [cv2.IMWRITE_JPEG_QUALITY, self.jpeg_quality])
            if ok:
                cmsg = CompressedImage()
                cmsg.header = src.header
                cmsg.format = 'jpeg'
                cmsg.data = jpg.tobytes()
                self.compressed_pub.publish(cmsg)


def main():
    rclpy.init()
    node = AprilTagOverlay()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()