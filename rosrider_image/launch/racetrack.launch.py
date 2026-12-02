from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    racetrack_navigation = Node(
        package='rosrider_image',
        executable='racetrack.py',
        name='racetrack',
        parameters=[{
            'ekf_topic': '/odometry/filtered_local',
            'pose_topic': '/robot_pose_leveled',
            'cmd_topic': '/cmd_vel',
            'use_sim_time': False,
            # speed
            'v_max': 0.4,
            'v_entry': 0.35,
            'linear_accel': 0.05,
            'linear_decel': 0.1,
            # steering
            'pose_latency_sec': 0.12,
            'k_heading': 5.0,
            'k_lateral': 6.0,
        }],
        output='screen',
        emulate_tty=True,
    )

    return LaunchDescription([racetrack_navigation])