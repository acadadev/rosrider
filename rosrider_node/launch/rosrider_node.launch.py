from launch import LaunchDescription
from ament_index_python.packages import get_package_share_directory
import launch_ros.actions
import os
import yaml
from launch.substitutions import EnvironmentVariable
import pathlib
import launch.actions
from launch.actions import DeclareLaunchArgument

def generate_launch_description():

    # joystick (laptop) -> /cmd_vel_joy   (priority 100) \
    #                                                      twist_mux -> /cmd_vel -> rosrider_node
    # nav2 / others     -> /cmd_vel_stack (priority 10)  /

    ROBOT_MODEL = os.environ['ROBOT_MODEL']

    pkg_rosrider_node = get_package_share_directory('rosrider_node')

    urdf = os.path.join(get_package_share_directory('rosrider_description'), 'urdf', ROBOT_MODEL + '.urdf')
    twist_mux_config = os.path.join(pkg_rosrider_node, 'param', 'twist_mux.yaml')

    return LaunchDescription([
        launch_ros.actions.Node(
            package='rosrider_node',
            executable='rosrider_node',
            name='rosrider_node',
            output='screen',
            parameters=[os.path.join(pkg_rosrider_node, 'param', ROBOT_MODEL + '.yaml')],
           ),
        launch_ros.actions.Node(
            package='twist_mux',
            executable='twist_mux',
            name='twist_mux',
            output='screen',
            parameters=[
                twist_mux_config,
                {'use_sim_time': False},
            ],
            remappings=[
                ('cmd_vel_out', 'cmd_vel'),
            ],
           ),
])
