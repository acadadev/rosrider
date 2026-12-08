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
            'card_ids': [100, 101, 102, 103],
            'card_commands': ['start', 'stop', 'program_follow', 'program_racetrack'],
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

    # program_follow / program_racetrack cards: stop one program's services, start the other's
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

    return LaunchDescription([card_commander, program_switcher])
