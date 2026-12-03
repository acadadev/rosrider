import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription

from launch_ros.actions import Node


def generate_launch_description():

    # joystick (laptop) -> /cmd_vel_joy   (priority 100) \
    #                                                      twist_mux -> /cmd_vel
    # follow            -> /cmd_vel_stack (priority 10)  /
    # Run this OR racetrack, not both: they react to the same start / stop words.

    pkg_rosrider_node = get_package_share_directory('rosrider_node')
    twist_mux_config = os.path.join(pkg_rosrider_node, 'param', 'twist_mux.yaml')

    follow = Node(
        package='rosrider_image',
        executable='follow.py',
        name='follow',
        parameters=[{
            'cmd_topic': '/cmd_vel_stack',
            'odom_topic': '/odom',
            'use_sim_time': False,
            'rate_hz': 32.0,
            'target_ids': [0],
            # turning
            'k_turn': 3.0,
            'deadband_deg': 2.0,
            'w_accel': 6.0,
            'speed': 'normal',          # slow 0.8 / normal 1.5 / fast 2.5 rad/s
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
        follow,
    ])
