import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    pkg_rosrider_node = get_package_share_directory('rosrider_node')
    twist_mux_config = os.path.join(pkg_rosrider_node, 'param', 'twist_mux.yaml')

    twist_mux_node = Node(
        package='twist_mux',
        executable='twist_mux',
        name='twist_mux',
        output='screen',
        parameters=[
            twist_mux_config,
            {'use_sim_time': False}
        ],
        remappings=[
            ('cmd_vel_out', 'cmd_vel')
        ]
    )

    return LaunchDescription([
        twist_mux_node
    ])