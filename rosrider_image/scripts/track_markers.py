#!/usr/bin/env python3
'''
Copyright (c) 2026 Acada Robotics and Can Altineller

track_markers.py: the track file's zones (junction, junction_core, spur, dock, ...) as RViz
markers, for watching the robot on the carpet. Run it on the viewing machine, not on the
robot: it only reads the track file and carpet/zone.

Publishes visualization_msgs/MarkerArray on carpet/track_markers (latched), in map: each
zone box as a faint translucent slab with a thin outline (EDGE_M, about a pixel with the
whole carpet in view). The zone carpet_driver says the robot is in (carpet/zone, latched)
is filled brighter; 'road' lights none.

    ros2 run rosrider_image track_markers.py
    ros2 run rosrider_image track_markers.py --ros-args -p track:=mat_16x4_stadium.yaml

Parameters: track (floor_21x11_track.yaml, a file in rosrider_image/floor, or a path),
frame_id (map).
'''
import os

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import ColorRGBA, String
from visualization_msgs.msg import Marker, MarkerArray

# zone name -> (r, g, b); others grey
COLOURS = {'junction': (1.0, 0.75, 0.0), 'junction_core': (1.0, 0.35, 0.0),
           'spur': (0.2, 0.8, 0.9), 'dock': (0.3, 0.9, 0.3)}
ALPHA_IDLE, ALPHA_IN = 0.05, 0.25
ALPHA_SCALE = {'dock': 0.5}                 # the big dock box fainter still
EDGE_M = 0.003
Z = 0.001                                   # just above the floor, under the paths (0.002)


class TrackMarkers(Node):

    def __init__(self):
        super().__init__('track_markers')
        track = self.declare_parameter('track', 'floor_21x11_track.yaml').value
        self.frame = self.declare_parameter('frame_id', 'map').value
        if not os.path.isabs(track):
            track = os.path.join(get_package_share_directory('rosrider_image'), 'floor', track)
        with open(track) as f:
            self.zones = yaml.safe_load(f).get('zones', {})
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(MarkerArray, 'carpet/track_markers', latched)
        self.create_subscription(String, 'carpet/zone', self.on_zone, latched)
        self.get_logger().info(f'{len(self.zones)} zones from {track}')
        self.publish(None)

    def on_zone(self, msg):
        self.publish(msg.data)

    def publish(self, inside):
        out = MarkerArray()
        for k, (name, ((x0, y0), (x1, y1))) in enumerate(sorted(self.zones.items())):
            r, g, b = COLOURS.get(name, (0.6, 0.6, 0.6))
            x0, x1, y0, y1 = min(x0, x1), max(x0, x1), min(y0, y1), max(y0, y1)
            fill = self.marker('fill', k, Marker.CUBE)
            fill.pose.position.x, fill.pose.position.y, fill.pose.position.z = (x0 + x1) / 2, (y0 + y1) / 2, Z
            fill.scale.x, fill.scale.y, fill.scale.z = x1 - x0, y1 - y0, 0.001
            a = (ALPHA_IN if name == inside else ALPHA_IDLE) * ALPHA_SCALE.get(name, 1.0)
            fill.color = ColorRGBA(r=r, g=g, b=b, a=a)
            edge = self.marker('edge', k, Marker.LINE_STRIP)
            edge.scale.x = EDGE_M
            edge.color = ColorRGBA(r=r, g=g, b=b, a=0.8)
            edge.points = [Point(x=x, y=y, z=Z) for x, y in
                           ((x0, y0), (x1, y0), (x1, y1), (x0, y1), (x0, y0))]
            out.markers += [fill, edge]
        self.pub.publish(out)

    def marker(self, ns, k, kind):
        m = Marker()
        m.header.frame_id = self.frame
        m.ns, m.id, m.type, m.action = ns, k, kind, Marker.ADD
        m.pose.orientation.w = 1.0
        return m


def main():
    rclpy.init()
    node = TrackMarkers()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
