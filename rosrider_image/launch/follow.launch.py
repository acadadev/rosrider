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
            'follow_ids': [0],                  # turn in place towards these
            'approach_ids': [1, 2, 3, 4, 5, 6], # the six faces of one cube: come to it
            'cube_size': 0.15,                  # m: cube side (tags 0.12 m, see apriltag.yaml)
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
            # driving to the cube
            'stop_dist': 0.25,          # m: stop this far from the cube centre
            'resume_dist': 0.08,        # m: drive again once the cube is this much further
            'k_v': 1.0,                 # m/s per m to go (2.0 arrives faster)
            'drive_deg': 30.0,          # only drive when the cube is within this
            'v_accel': 0.3,             # m/s^2
            'v_decel': 0.8,             # m/s^2
            'speed': 'normal',          # turn / drive: slow 1.0/0.1, normal 1.5/0.2, fast 2.5/0.3
            'start_enabled': True,      # follow from boot: turns as soon as it sees the card
        }],
        output='screen',
        emulate_tty=True,
    )

    return LaunchDescription([follow])
