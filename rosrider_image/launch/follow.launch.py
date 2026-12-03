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
            'k_turn': 5.0,              # rad/s per rad of error
            'w_min': 0.0,               # turn-rate floor; 0: closed-loop driver handles low rates
            'start_deg': 5.0,           # start turning when the card is this far off ...
            'stop_deg': 1.5,            # ... and turn until it is within this
            't_coast': 0.1,             # s: stop early by the roll after the stop
            'w_accel': 10.0,            # rad/s^2
            # prediction
            'rate_tau': 0.1,            # s: smoothing of the card's angular rate
            'lost_sec': 1.0,            # predict through dropouts this long, then stop
            'speed': 'normal',          # slow 1.0 / normal 1.5 / fast 2.5 rad/s
            'start_enabled': True,      # follow from boot: turns as soon as it sees the card
        }],
        output='screen',
        emulate_tty=True,
    )

    return LaunchDescription([follow])
