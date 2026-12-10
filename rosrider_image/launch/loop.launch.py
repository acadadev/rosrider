'''
Copyright (c) 2026 Acada Robotics and Can Altineller

loop: carpet_driver on the AprilTag mat, on the robot (loop_upstart).

carpet_driver fuses /carpet_pose (april_localization.launch.py) with the wheel odometry
/odom -> /carpet/fused_pose and map -> odom, and drives the mat's loop
(rosrider_image/floor/mat_16x4_track.yaml: one clockwise lane round the edge cells, the
dock on it by the top-left corner, facing east) on /card/command: start, stop, estop,
dock, speed_slow / speed_normal / speed_fast, calibrate_trim / _spin / _optical. Idle it
only localizes. It drives /cmd_vel_stack; twist_mux (rosrider_node.launch.py) forwards it
to /cmd_vel, the joystick on /cmd_vel_joy taking priority. odom -> base_footprint is
rosrider_node's (BROADCAST_TF2 in param/duckiebot.yaml).

  ros2 topic pub --once /card/command std_msgs/msg/String "{data: start}"
'''
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    pkg_rosrider_image = get_package_share_directory('rosrider_image')

    carpet_driver = Node(
        package='rosrider_image',
        executable='carpet_driver.py',
        name='carpet_driver',
        parameters=[{
            'track_file': os.path.join(pkg_rosrider_image, 'floor', 'mat_16x4_track.yaml'),
            'odom_topic': '/odom',
            'cmd_topic': '/cmd_vel_stack',
            'start_spot': 1, 'calibrate_spot': 1,        # the dock, the lane's start
            'base_width': 0.1,                           # BASE_WIDTH in param/duckiebot.yaml
            'control_hz': 20.0,                          # the board's odometry UPDATE_RATE
            'use_sim_time': False,
        }],
        output='screen',
        emulate_tty=True,
    )

    return LaunchDescription([
        carpet_driver,
    ])
