from launch import LaunchDescription

from launch_ros.actions import Node


def generate_launch_description():

    # racetrack publishes to /cmd_vel_stack; twist_mux (started by rosrider_node.launch.py)
    # forwards it to /cmd_vel, with the joystick on /cmd_vel_joy taking priority.

    racetrack_navigation = Node(
        package='rosrider_image',
        executable='racetrack.py',
        name='racetrack',
        parameters=[{
            'ekf_topic': '/odometry/filtered_local',
            'pose_topic': '/robot_pose_leveled',
            'cmd_topic': '/cmd_vel_stack',
            'use_sim_time': False,
            'rate_hz': 20.0,                # matches board odom UPDATE_RATE 20 (was 32; EKF runs at 25)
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

    return LaunchDescription([
        racetrack_navigation,
    ])
