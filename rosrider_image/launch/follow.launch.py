from launch import LaunchDescription

from launch_ros.actions import Node


def generate_launch_description():

    # follow -> /cmd_vel_stack (priority 10) -> twist_mux (in the rosrider service) -> /cmd_vel
    # Run this OR carpet_driver (carpet_driver.launch.py), not both: they react to the same start / stop words.

    follow = Node(
        package='rosrider_image',
        executable='follow.py',
        name='follow',
        parameters=[{
            'cmd_topic': '/cmd_vel_stack',
            'odom_topic': '/odom',
            'use_sim_time': False,
            'rate_hz': 32.0,
            'follow_ids': [550],                # turn in place towards these (cards are 500+)
            'approach_ids': [551, 552, 553, 554, 555, 556],  # the six faces of one cube: come to it
            'cube_size': 0.15,                  # m: cube side (tags 0.12 m, see apriltag.yaml)
            # turning
            'k_turn': 7.0,              # rad/s per rad of error (was 5.0)
            'w_min': 0.0,               # turn-rate floor; 0: closed-loop driver handles low rates
            'start_deg': 2.0,           # start turning when the card is this far off ... (was 3)
            'stop_deg': 1.0,            # ... and turn until it is within this (was 1.5)
            't_coast': 0.1,             # s: stop early by the roll after the stop
            'w_accel': 15.0,            # rad/s^2 (was 10)
            # prediction
            'rate_tau': 0.07,           # s: smoothing of the card's angular rate (was 0.1)
            'lost_sec': 1.0,            # predict through dropouts this long, then stop
            # driving to the cube
            'stop_dist': 0.25,          # m: stop this far from the cube centre
            'resume_dist': 0.08,        # m: drive again once the cube is this much further
            'k_v': 2.0,                 # m/s per m to go (was 1.0: full speed until closer)
            'v_min': 0.3,               # m/s: start straight at this, never slower while driving
            'drive_deg': 45.0,          # only drive when the cube is within this (was 30)
            'v_accel': 0.2,             # m/s^2 (was 0.3)
            'v_decel': 0.8,             # m/s^2
            'speed_w_max': [1.0, 1.5, 2.5],    # rad/s: slow / normal / fast
            'speed_v_max': [0.4, 0.5, 0.6],     # m/s: slow / normal / fast, climbs from v_min to this
            'speed': 'normal',
            'start_enabled': True,      # follow from boot: turns as soon as it sees the card
        }],
        output='screen',
        emulate_tty=True,
    )

    return LaunchDescription([follow])
