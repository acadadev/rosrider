from launch import LaunchDescription

from launch_ros.actions import Node


def generate_launch_description():

    # follow -> /cmd_vel_stack (priority 10) -> twist_mux (in the rosrider service) -> /cmd_vel
    # Run this OR racetrack, not both: they react to the same start / stop words.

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
            'start_enabled': True,      # follow from boot: turns as soon as it sees the card
        }],
        output='screen',
        emulate_tty=True,
    )

    return LaunchDescription([follow])
