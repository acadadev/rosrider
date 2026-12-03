import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription

from launch_ros.actions import Node


def generate_launch_description():

    # joystick (laptop) -> /cmd_vel_joy   (priority 100) \
    #                                                      twist_mux -> /cmd_vel
    # racetrack         -> /cmd_vel_stack (priority 10)  /

    pkg_rosrider_node = get_package_share_directory('rosrider_node')
    twist_mux_config = os.path.join(pkg_rosrider_node, 'param', 'twist_mux.yaml')

    racetrack_navigation = Node(
        package='rosrider_image',
        executable='racetrack.py',
        name='racetrack',
        parameters=[{
            'ekf_topic': '/odometry/filtered_local',
            'pose_topic': '/robot_pose_leveled',
            'cmd_topic': '/cmd_vel_stack',
            'use_sim_time': False,
            # speed
            'v_max': 0.4,
            'v_entry': 0.35,
            'linear_accel': 0.05,
            'linear_decel': 0.1,
            # steering
            'pose_latency_sec': 0.12,
            'ff_preview_exit_sec': 0.15,    # was 0.35 (old motors); new motors stop turning when told
            'k_heading': 5.0,
            'k_lateral': 6.0,
        }],
        output='screen',
        emulate_tty=True,
    )

    twist_mux_node = Node(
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
    )

    return LaunchDescription([
        twist_mux_node,
        racetrack_navigation,
    ])
