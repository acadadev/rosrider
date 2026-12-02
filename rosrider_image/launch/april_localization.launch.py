import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():

    pkg_rosrider_image = get_package_share_directory('rosrider_image')

    ekf_config_path = os.path.join(pkg_rosrider_image, 'param', 'ekf_odom_optical.yaml')

    apriltag_localization = Node(
        package='rosrider_image',
        executable='apriltag_localization.py',
        name='apriltag_localization',
        parameters=[
            {'map_frame': 'odom'},
            {'base_frame': 'base_link'},
            {'use_sim_time': False},
            {'tilt_threshold_rad': 0.4},
        ],
        output='screen'
    )

    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_local_node',
        parameters=[
            ekf_config_path,
            {'use_sim_time': False}
        ],
        remappings=[('/odometry/filtered', '/odometry/filtered_local')],
        output='screen'
    )

    return LaunchDescription([
        apriltag_localization,
        ekf_node
    ])