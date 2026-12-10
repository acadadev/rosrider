'''
Copyright (c) 2026 Acada Robotics and Can Altineller

carpet_localization: the robot's pose on the AprilTag mat. On the robot
(carpet_localization_upstart) with the defaults; the gazebo april worlds include it with use_sim_time:=true and their
rectified camera's camera_info.

carpet_localization fits the corners of every mat tag in /detections (april.launch.py's
apriltag_node, on the raw /camera/image_raw) with camera_info's intrinsics, as
apriltag_ros does -> /carpet_pose, in map. undistort_corners:=true would first undistort
the corners with camera_info's d (equidistant); compare the fit rms (--log-level
carpet_localization:=debug) before keeping it. The mat: 16 x 4 tags, 0.25 m apart, black
squares 0.12 m, tag 0 at the origin (rosrider_image/floor/mat_16x4_track.yaml). The
fusion with odometry, and map -> odom, are carpet_driver's (carpet_driver.launch.py), which
localizes idle as well.

Arguments: use_sim_time (false), camera_info_topic (/camera/camera_info),
undistort_corners (false).
'''
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():

    carpet_localization = Node(
        package='rosrider_image',
        executable='carpet_localization.py',
        name='carpet_localization',
        parameters=[{
            'nx': 16, 'ny': 4, 'pitch': 0.25, 'tag_size': 0.12,
            'undistort_corners': ParameterValue(LaunchConfiguration('undistort_corners'), value_type=bool),
            'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
        }],
        remappings=[('camera_info', LaunchConfiguration('camera_info_topic'))],
        output='screen',
        emulate_tty=True,
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('camera_info_topic', default_value='/camera/camera_info'),
        DeclareLaunchArgument('undistort_corners', default_value='false',
                              description='K only (false), like apriltag_ros; true: undistort the corners with d'),
        carpet_localization,
    ])
