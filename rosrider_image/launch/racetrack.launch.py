import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node


def generate_launch_description():

    # joystick  -> /cmd_vel_joy   (priority 100) \
    #                                              twist_mux -> /cmd_vel
    # racetrack -> /cmd_vel_stack (priority 10)  /
    # use_joy:=false if the joystick runs elsewhere (e.g. on the laptop, publishing /cmd_vel_joy)

    pkg_rosrider_node = get_package_share_directory('rosrider_node')
    twist_mux_config = os.path.join(pkg_rosrider_node, 'param', 'twist_mux.yaml')
    custom_joy_config = os.path.join(pkg_rosrider_node, 'param', 'f710.config.yaml')

    use_joy = LaunchConfiguration('use_joy')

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
            'k_heading': 5.0,
            'k_lateral': 6.0,
        }],
        output='screen',
        emulate_tty=True,
    )

    joy_node = Node(
        package='joy',
        executable='joy_node',
        name='joy_node',
        output='screen',
        parameters=[{
            'device_id': 0,
            'deadzone': 0.3,
            'autorepeat_rate': 20.0,
            'use_sim_time': False,
        }, custom_joy_config],
        condition=IfCondition(use_joy),
    )

    teleop_twist_joy_node = Node(
        package='teleop_twist_joy',
        executable='teleop_node',
        name='teleop_twist_joy_node',
        output='screen',
        parameters=[
            custom_joy_config,
            {'publish_stamped_twist': False},
            {'use_sim_time': False},
        ],
        remappings=[
            ('/cmd_vel', '/cmd_vel_joy'),
        ],
        condition=IfCondition(use_joy),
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
        DeclareLaunchArgument('use_joy', default_value='true'),
        twist_mux_node,
        joy_node,
        teleop_twist_joy_node,
        racetrack_navigation,
    ])
