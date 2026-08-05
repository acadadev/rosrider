import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch.conditions import IfCondition

ROBOT_MODEL = os.environ['ROBOT_MODEL']


def generate_launch_description():

    pkg_rosrider_nav = get_package_share_directory('rosrider_nav')
    pkg_rosrider_node = get_package_share_directory('rosrider_node')

    params_file = LaunchConfiguration('params_file', default=os.path.join(pkg_rosrider_nav, 'param', 'nav2_params_' + ROBOT_MODEL + '.yaml'))
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    use_twist_mux = LaunchConfiguration('use_twist_mux', default='false')

    twist_mux_config = os.path.join(pkg_rosrider_node, 'param', 'twist_mux.yaml')
    nav2_launch_dir = os.path.join(get_package_share_directory('nav2_bringup'), 'launch')

    twist_mux_node = Node(
        package='twist_mux',
        executable='twist_mux',
        name='twist_mux',
        output='screen',
        parameters=[
            twist_mux_config,
            {'use_sim_time': use_sim_time}
        ],
        remappings=[
            ('cmd_vel_out', 'cmd_vel')
        ],
        condition=IfCondition(use_twist_mux)
    )

    nav2_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([nav2_launch_dir, '/navigation_launch.py']),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'params_file': params_file
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=params_file),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('use_twist_mux', default_value='false'),
        twist_mux_node,
        nav2_bringup
    ])