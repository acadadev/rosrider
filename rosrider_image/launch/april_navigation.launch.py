import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():

    pkg_rosrider_image = get_package_share_directory('rosrider_image')

    apriltag_navigation = Node(
        package='rosrider_image',
        executable='apriltag_navigation.py',
        name='apriltag_navigation',
        parameters=[
            {'odom_topic': '/odometry/filtered_local'},
            {'cmd_topic': '/cmd_vel_stack'},
            {'use_sim_time': False}
        ],
        output='screen'
    )


    return LaunchDescription([
        apriltag_navigation
    ])