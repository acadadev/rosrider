from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    card_commander = Node(
        package='rosrider_image',
        executable='card_commander.py',
        name='card_commander',
        parameters=[{
            'detections_topic': '/detections',
            'command_topic': '/card/command',
            'use_sim_time': False,
            # cards: same family as the floor, IDs outside the floor range 0..63
            'family': '36h11',
            # printed set: rosrider_image/cards/make_cards.py. All cards are 500+:
            # 500-502 start/stop/estop, 510-512 speed, 520+ ADMIN, 530-538 dock_0 .. dock_8,
            # 524 reboot (was calibrate optical); 550+ follow (follow.launch.py); 585 WING ATTACK
            # PLAN R = radio_off, 586 OPA111 = radio_on (program_switcher)
            'card_ids': [500, 501, 502, 510, 511, 512, 520, 521, 522, 523, 524,
                         *range(530, 539), 585, 586],
            'card_commands': ['start', 'stop', 'estop', 'speed_slow', 'speed_normal', 'speed_fast',
                              'program_follow', 'program_loop',
                              'calibrate_trim', 'calibrate_spin', 'reboot',
                              *(f'dock_{n}' for n in range(9)), 'radio_off', 'radio_on'],
            # must be held up hold_sec: a glimpse does not reboot or silence the robot
            'hold_words': ['reboot', 'poweroff', 'radio_off'],
            'hold_sec': 1.5,
            # filtering
            'min_margin': 50.0,
            'confirm_frames': 3,
            'stop_confirm_frames': 1,
            'max_gap_sec': 0.6,
            'rearm_sec': 1.0,
            'min_interval_sec': 2.0,
            'floor_tag_count': 64,
        }],
        output='screen',
        emulate_tty=True,
    )

    # program_follow / program_loop cards: stop one program's services, start the other's;
    # reboot / poweroff / radio_off / radio_on: see program_switcher.py
    program_switcher = Node(
        package='rosrider_image',
        executable='program_switcher.py',
        name='program_switcher',
        parameters=[{
            'command_topic': '/card/command',
            'active_topic': '/program/active',
            'use_sim_time': False,
        }],
        output='screen',
        emulate_tty=True,
    )

    # the robot nods when it takes a card while standing (no lamp to show it): cmd_vel_nod,
    # a twist_mux input above the programs, below the joystick
    nod = Node(
        package='rosrider_image',
        executable='nod.py',
        name='nod',
        parameters=[{
            'command_topic': '/card/command',
            'quiet_words': ['stop', 'estop'],
            'nod_w': 2.5,
            'nod_sec': 0.12,
            'use_sim_time': False,
        }],
        output='screen',
        emulate_tty=True,
    )

    return LaunchDescription([card_commander, program_switcher, nod])
