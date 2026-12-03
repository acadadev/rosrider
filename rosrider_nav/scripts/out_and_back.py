#!/usr/bin/env python3
# Shuttle forever between two fixed points in the map frame:
#   A = robot pose when the script starts (or START below)
#   B = DISTANCE metres straight ahead of A
# At B the robot turns to face A, at A it turns to face B again.
# Every goal is the same absolute map pose, so localization (slam_toolbox)
# corrects drift each lap instead of errors accumulating like odometry moves.

import math
import sys
import time

import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from tf2_ros import Buffer, TransformListener
from tf_transformations import euler_from_quaternion, quaternion_from_euler

DISTANCE = 1.0          # m from A to B
START = None            # None = current pose, or fixed (x, y, yaw) in map
MAP_FRAME = 'map'
BASE_FRAME = 'base_link'
PAUSE = 1.0             # s to wait at each end
MAX_FAILURES = 3        # consecutive failed goals before giving up


class PoseReader:
    """Reads the robot pose from TF using its own node, so it never
    competes with BasicNavigator for spinning."""

    def __init__(self):
        self.node = rclpy.create_node('out_and_back_tf')
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self.node)

    def get(self, timeout=10.0):
        end = time.time() + timeout
        # spin a little first so the buffer holds a fresh transform
        while time.time() < end:
            rclpy.spin_once(self.node, timeout_sec=0.1)
            if self.buffer.can_transform(MAP_FRAME, BASE_FRAME, Time()):
                rclpy.spin_once(self.node, timeout_sec=0.1)
                t = self.buffer.lookup_transform(MAP_FRAME, BASE_FRAME, Time())
                q = t.transform.rotation
                yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])[2]
                return t.transform.translation.x, t.transform.translation.y, yaw
        return None

    def destroy(self):
        self.node.destroy_node()


def make_pose(navigator, x, y, yaw):
    p = PoseStamped()
    p.header.frame_id = MAP_FRAME
    p.header.stamp = navigator.get_clock().now().to_msg()
    p.pose.position.x = x
    p.pose.position.y = y
    qx, qy, qz, qw = quaternion_from_euler(0.0, 0.0, yaw)
    p.pose.orientation.x = qx
    p.pose.orientation.y = qy
    p.pose.orientation.z = qz
    p.pose.orientation.w = qw
    return p


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def go(navigator, reader, name, x, y, yaw):
    """Drive to (x, y, yaw). Returns True on success."""
    if not navigator.goToPose(make_pose(navigator, x, y, yaw)):
        print(f"  goal to {name} rejected")
        return False
    while not navigator.isTaskComplete():
        pass
    result = navigator.getResult()
    if result != TaskResult.SUCCEEDED:
        print(f"  goal to {name}: {result.name}")
        return False
    pose = reader.get(timeout=2.0)
    if pose:
        dxy = math.hypot(pose[0] - x, pose[1] - y)
        dyaw = math.degrees(abs(wrap(pose[2] - yaw)))
        print(f"  at {name}: off by {dxy * 100:.1f} cm, {dyaw:.1f} deg")
    return True


def main():
    # Let Ctrl+C raise KeyboardInterrupt so we can cancel the active goal.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    navigator = BasicNavigator()
    reader = PoseReader()

    ok = True
    try:
        if START is not None:
            ax, ay, ayaw = START
        else:
            pose = reader.get(timeout=15.0)
            if pose is None:
                print(f"No TF {MAP_FRAME} -> {BASE_FRAME}; is localization running?")
                ok = False
                return 1
            ax, ay, ayaw = pose
        bx = ax + DISTANCE * math.cos(ayaw)
        by = ay + DISTANCE * math.sin(ayaw)
        byaw = wrap(ayaw + math.pi)

        print(f"A = ({ax:.3f}, {ay:.3f}, {math.degrees(ayaw):.1f} deg)")
        print(f"B = ({bx:.3f}, {by:.3f}, {math.degrees(byaw):.1f} deg)")
        print("Shuttling A <-> B. Press Ctrl+C to stop.")

        legs = [('B', bx, by, byaw), ('A', ax, ay, ayaw)]
        lap = 0
        failures = 0
        while True:
            lap += 1
            print(f"Lap {lap}")
            for name, x, y, yaw in legs:
                # retry the same fixed goal until it succeeds
                while not go(navigator, reader, name, x, y, yaw):
                    failures += 1
                    if failures >= MAX_FAILURES:
                        print(f"{failures} failures in a row, stopping.")
                        ok = False
                        return 1
                    time.sleep(2.0)
                failures = 0
                time.sleep(PAUSE)
    except KeyboardInterrupt:
        print("\nInterrupted, cancelling current goal...")
        navigator.cancelTask()
    finally:
        reader.destroy()
        navigator.destroy_node()
        rclpy.try_shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
