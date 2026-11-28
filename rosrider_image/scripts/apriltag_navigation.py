#!/usr/bin/env python3

import os
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
import math
import time
import subprocess

class AbsoluteWaypointExecutor(Node):

    def __init__(self):

        super().__init__('odometry_waypoint_executor')

        self.experiment_name = os.environ.get('EXPERIMENT_NAME', 'default')
        self.planned_turns = int(os.environ.get('PLANNED_TURNS', 0))
        self.completed_turns_count = 0

        self.current_step_index = 0
        self.mission_complete = False
        self.optical_routing = self.declare_parameter('optical_routing', False).value

        self.odom_topic = self.declare_parameter('odom_topic', '/odom').value
        self.cmd_topic = self.declare_parameter('cmd_topic', '/cmd_vel').value

        self.cmd_vel_pub = self.create_publisher(Twist, self.cmd_topic, 1) # keep last 1 in queue
        self.odom_sub = self.create_subscription(Odometry, self.odom_topic, self.odom_callback, 1)
        self.pose_sub = self.create_subscription(PoseWithCovarianceStamped, '/robot_pose_leveled', self.pose_callback, 1)

        self.dt = self.declare_parameter('dt', 0.05).value # TODO: notice this is 20hz

        self.control_timer = self.create_timer(self.dt, self.control_loop)

        self.sequence_serpent = [
            ['POINT', 3.5, 0.0],
            ['HEADING', -90.0],
            ['POINT', 3.5, -0.25],
            ['HEADING', -180.0],
            ['POINT', 0.0, -0.25],
            ['HEADING', -90.0],
            ['POINT', 0.0, -0.50],
            ['HEADING', 0.0],
            ['POINT', 3.5, -0.50],
            ['HEADING', -90.0],
            ['POINT', 3.5, -0.75],
            ['HEADING', -180.0],
            ['POINT', 0.0, -0.75],
            ['HEADING', 90.0],
            ['POINT', 0.0, 0.0],
            ['HEADING', 0.0]
        ]

        self.sequence = [
            ['POINT', 3.5, -0.125],
            ['HEADING', -90.0],
            ['POINT', 3.5, -0.625],
            ['HEADING', -180.0],
            ['POINT', 0.5, -0.625],
            ['HEADING', 90.0],
            ['POINT', 0.5, -0.125],
            ['HEADING', 0.0]
        ]

        # System & Safety Parameters
        self.optical_timeout_sec = self.declare_parameter('optical_timeout_sec', 2.0).value
        self.waypoint_timeout_sec = self.declare_parameter('waypoint_timeout_sec', 30.0).value

        # Angular Parameters (HEADING)
        self.turn_min = self.declare_parameter('turn_min', 1.0).value
        self.turn_max = self.declare_parameter('turn_max', 1.57).value
        self.turn_gain = self.declare_parameter('turn_gain', 3.2).value
        self.turn_tolerance = math.radians(self.declare_parameter('turn_tolerance_deg', 30.0).value)
        self.turn_recovery = self.declare_parameter('turn_recovery', -1.0).value

        # Linear Parameters (POINT)
        self.linear_min = self.declare_parameter('linear_min', 0.12).value
        self.linear_max = self.declare_parameter('linear_max', 0.5).value
        self.linear_accel = self.declare_parameter('linear_accel', 0.2).value
        self.linear_decel = self.declare_parameter('linear_decel', 0.2).value
        self.linear_xy_tolerance = self.declare_parameter('linear_xy_tolerance', 0.2).value
        self.linear_heading_gain = self.declare_parameter('linear_heading_gain', 4.8).value
        self.linear_max_angular_correction = self.declare_parameter('linear_max_angular_correction', 1.57).value
        self.linear_heading_throttle_angle = math.radians(self.declare_parameter('linear_heading_throttle_angle_deg', 15.0).value)

        # Shared Tracking States
        self.current_x = None
        self.current_y = None
        self.current_yaw = None

        # Hybrid Data Sources
        self.odom_x = None
        self.odom_y = None
        self.odom_yaw = None

        self.optical_x = None
        self.optical_y = None
        self.optical_yaw = None

        # Active Step Status Flags
        self.step_initialized = False
        self.step_start_time = None

        # For 'HEADING' steps
        self.target_heading_rad = 0.0
        self.initial_heading_error = 0.0
        self.captured_cruise_speed = None

        # For 'POINT' steps
        self.target_x = 0.0
        self.target_y = 0.0
        self.current_linear_cmd = 0.0

        # Recovery Watchdog States
        self.last_optical_pose_time = None
        self.in_recovery = False
        self.recovery_angle_turned = 0.0
        self.last_yaw_recovery = None

    def quaternion_to_yaw(self, q):
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    def normalize_angle(self, angle):
        while angle > math.pi:
            angle -= 2.0 * math.pi
        while angle < -math.pi:
            angle += 2.0 * math.pi
        return angle

    def pose_callback(self, msg):
        self.last_optical_pose_time = self.get_clock().now()

        # Update apriltags tracking data
        self.optical_x = msg.pose.pose.position.x
        self.optical_y = msg.pose.pose.position.y
        self.optical_yaw = self.quaternion_to_yaw(msg.pose.pose.orientation)

        if self.in_recovery:
            self.get_logger().info("Optical lock restored!")
            self.in_recovery = False
            self.step_initialized = False
            self.current_linear_cmd = 0.0

    def odom_callback(self, msg):
        # Update odometry tracking data
        self.odom_x = msg.pose.pose.position.x
        self.odom_y = msg.pose.pose.position.y

        q = msg.pose.pose.orientation
        self.odom_yaw = self.quaternion_to_yaw(q)

        if self.in_recovery:
            if self.last_yaw_recovery is not None:
                delta = self.normalize_angle(self.odom_yaw - self.last_yaw_recovery)
                self.recovery_angle_turned += abs(delta)
            self.last_yaw_recovery = self.odom_yaw
        else:
            self.last_yaw_recovery = None

    def control_loop(self):
        if self.mission_complete:
            return

        # Loop check: Cycle back to the beginning indefinitely
        if self.current_step_index >= len(self.sequence):
            self.get_logger().info("SEQUENCE FINISHED: LOOPING BACK.")
            self.current_step_index = 0
            self.step_initialized = False

        current_step = self.sequence[self.current_step_index]
        step_type = current_step[0]

        if self.optical_routing:
            # HYBRID
            if step_type == 'HEADING':
                self.current_x = self.odom_x
                self.current_y = self.odom_y
                self.current_yaw = self.odom_yaw
            elif step_type == 'POINT':
                self.current_x = self.optical_x
                self.current_y = self.optical_y
                self.current_yaw = self.optical_yaw
        else:
            self.current_x = self.odom_x
            self.current_y = self.odom_y
            self.current_yaw = self.odom_yaw


        if self.current_yaw is None:
            return

        # WATCHDOG & RECOVERY SYSTEM
        if self.last_optical_pose_time is not None:
            time_since_last_pose = (self.get_clock().now() - self.last_optical_pose_time).nanoseconds / 1e9

            if time_since_last_pose > self.optical_timeout_sec and not self.in_recovery:
                self.get_logger().warn(f"Optical tracking lost for {time_since_last_pose:.1f}s! Entering 360° Recovery Turn.")
                self.stop_robot()
                self.in_recovery = True
                self.recovery_angle_turned = 0.0
                if self.odom_yaw is not None:
                    self.last_yaw_recovery = self.odom_yaw

        if self.in_recovery:
            twist = Twist()
            if self.recovery_angle_turned >= (2.0 * math.pi):
                self.get_logger().error("Recovery rotation finished but optical pose is still lost. Halting.")
                self.stop_robot()
                return

            twist.angular.z = self.turn_recovery
            self.cmd_vel_pub.publish(twist)
            self.get_logger().info(f"[RECOVERY]: Searching for AprilTag... Turned: {math.degrees(self.recovery_angle_turned):.1f}°/360.0°")
            return

        # Waypoint TTL (Time-To-Live) Abort Check
        if self.step_initialized and self.step_start_time is not None:
            step_elapsed = (self.get_clock().now() - self.step_start_time).nanoseconds / 1e9
            if step_elapsed > self.waypoint_timeout_sec:
                self.get_logger().error(f"Step Timeout! Failed to complete within {self.waypoint_timeout_sec}s. Aborting.")
                self.mission_complete = True
                self.stop_robot()
                return

        twist = Twist()

        # STATE 1: ABSOLUTE HEADING PROFILE TURN
        if step_type == 'HEADING':
            if not self.step_initialized:
                target_deg = current_step[1]
                self.target_heading_rad = self.normalize_angle(math.radians(target_deg))
                self.initial_heading_error = abs(self.normalize_angle(self.target_heading_rad - self.current_yaw))
                self.captured_cruise_speed = None
                self.step_start_time = self.get_clock().now()
                self.step_initialized = True
                self.get_logger().info(f"Initializing Absolute Heading Turn to: {target_deg}°")

            current_error = self.normalize_angle(self.target_heading_rad - self.current_yaw)
            remaining_distance = abs(current_error)
            angle_turned_so_far = max(0.0, self.initial_heading_error - remaining_distance)
            turn_sign = 1.0 if current_error >= 0 else -1.0

            if remaining_distance < self.turn_tolerance:

                self.get_logger().info(f"Finished Heading Turn | Final Heading: {math.degrees(self.current_yaw):.2f}°")
                self.completed_turns_count += 1

                if self.planned_turns > 0 and self.completed_turns_count >= self.planned_turns:
                    self.get_logger().info("Mission Complete: Turns reached. Halting.")
                    self.mission_complete = True
                    self.stop_robot()
                    timestamp = time.strftime("%Y%m%d_%H%M%S")
                    output_file_path = f"/home/ros/april_simulations/{self.experiment_name}_{timestamp}.png"
                    try:
                        subprocess.run(['scrot', '-a', '1920,0,2560,1440', output_file_path], check=True)
                        self.get_logger().info("Screenshot captured successfully.")
                    except Exception as e:
                        self.get_logger().error(f"Failed to take screenshot: {e}")

                    os.system("killall -9 rviz2 gzserver gzclient ruby static_transform_publisher robot_state_publisher 2>/dev/null")
                    os.system("pkill -9 -f ros2")
                    os.system("pkill -9 -f launch")
                    os.system("killall -9 python3 rclpy 2>/dev/null")
                    os.system("ros2 daemon stop 2>/dev/null")
                    os._exit(0)
                else:
                    self.advance_sequence()
                return

            stage_angle = self.initial_heading_error / 3.0

            # Phase 1: Accelerate
            if angle_turned_so_far < stage_angle:
                speed = self.turn_min + (self.turn_gain * angle_turned_so_far)
                twist.angular.z = min(speed, self.turn_max) * turn_sign
                self.captured_cruise_speed = abs(twist.angular.z)
                # self.get_logger().info(f"[Turn Acceleration]: Heading: {math.degrees(self.current_yaw):.1f}° / Target: {math.degrees(self.target_heading_rad):.1f}° | Cmd: {twist.angular.z:.3f}")

            # Phase 2: Cruise
            elif angle_turned_so_far < (2.0 * stage_angle):
                if self.captured_cruise_speed is None:
                    self.captured_cruise_speed = self.turn_max
                twist.angular.z = self.captured_cruise_speed * turn_sign
                # self.get_logger().info(f"[Turn Cruise]: Heading: {math.degrees(self.current_yaw):.1f}° / Target: {math.degrees(self.target_heading_rad):.1f}° | Cmd: {twist.angular.z:.3f}")

            # Phase 3: Decelerate
            else:
                calculated_speed = self.turn_min + (self.turn_gain * remaining_distance)
                cruise_limit = self.captured_cruise_speed if self.captured_cruise_speed else self.turn_max
                twist.angular.z = min(max(calculated_speed, self.turn_min), cruise_limit) * turn_sign
                # self.get_logger().info(f"[Turn Deceleration]: Heading: {math.degrees(self.current_yaw):.1f}° / Target: {math.degrees(self.target_heading_rad):.1f}° | Cmd: {twist.angular.z:.3f}")

        # STATE 2: COORDINATE WAYPOINT (POINT)
        elif step_type == 'POINT':
            if not self.step_initialized:
                self.target_x = current_step[1]
                self.target_y = current_step[2]
                self.current_linear_cmd = 0.0
                self.step_start_time = self.get_clock().now()
                self.step_initialized = True
                self.get_logger().info(f"Initializing Move to Point: ({self.target_x}, {self.target_y})")

            dx = self.target_x - self.current_x
            dy = self.target_y - self.current_y
            distance = math.sqrt(dx ** 2 + dy ** 2)

            if distance < self.linear_xy_tolerance:
                self.get_logger().info(f"Finished Point Step {self.current_step_index}")
                self.advance_sequence()
                return

            stopping_distance = (self.current_linear_cmd ** 2 - self.linear_min ** 2) / (2.0 * self.linear_decel)
            stopping_distance = max(0.0, stopping_distance)

            if distance <= stopping_distance:
                target_speed = math.sqrt(self.linear_min ** 2 + 2.0 * self.linear_decel * distance)
                self.current_linear_cmd = max(min(target_speed, self.current_linear_cmd), self.linear_min)
                phase_log = "Linear Deceleration"
            else:
                self.current_linear_cmd += self.linear_accel * self.dt
                self.current_linear_cmd = min(self.current_linear_cmd, self.linear_max)
                phase_log = "Linear Acceleration/Cruise"

            target_heading = math.atan2(dy, dx)
            heading_error = self.normalize_angle(target_heading - self.current_yaw)

            # Forward Velocity Heading Throttle
            if abs(heading_error) > self.linear_heading_throttle_angle:
                self.current_linear_cmd = 0.0  # Reset acceleration profile
                twist.linear.x = 0.0  # Zero out forward velocity to pivot
                phase_log = "Linear Throttle (Pivoting)"
            else:
                twist.linear.x = self.current_linear_cmd

            # apply angular correction with bounds
            twist.angular.z = max(min(self.linear_heading_gain * heading_error, self.linear_max_angular_correction), -self.linear_max_angular_correction)

            # self.get_logger().info(f"[{phase_log}]: Dist: {distance:.3f}m | Brake Window: {stopping_distance:.3f}m | Vel Cmd: {twist.linear.x:.3f}")

        self.cmd_vel_pub.publish(twist)

    def advance_sequence(self):
        # TODO self.stop_robot()
        self.step_initialized = False
        self.current_step_index += 1

    def stop_robot(self):
        stop_msg = Twist()
        self.cmd_vel_pub.publish(stop_msg)
        self.current_linear_cmd = 0.0


def main(args=None):
    rclpy.init(args=args)
    node = AbsoluteWaypointExecutor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        print("\n[Ctrl+C Detected] Shutting down node safely...")
        stop_node = rclpy.create_node('emergency_stop_node')
        pub = stop_node.create_publisher(Twist, '/cmd_vel', 10)

        emergency_stop_msg = Twist()
        pub.publish(emergency_stop_msg)

        time.sleep(0.1)

        node.destroy_node()
        stop_node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()