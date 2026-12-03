import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

ROBOT_MODEL = os.environ['ROBOT_MODEL']


def generate_launch_description():

    pkg_rosrider_nav = get_package_share_directory('rosrider_nav')

    params_file = LaunchConfiguration('params_file', default=os.path.join(pkg_rosrider_nav, 'param', 'nav2_params_' + ROBOT_MODEL + '.yaml'))
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')

    nav2_launch_dir = os.path.join(get_package_share_directory('nav2_bringup'), 'launch')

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
        nav2_bringup
    ])