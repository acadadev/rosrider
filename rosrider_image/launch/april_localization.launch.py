'''
Copyright (c) 2026 Acada Robotics and Can Altineller

april_localization: the robot's pose on the AprilTag mat, on the robot (localization_upstart).

carpet_localization fits the corners of every mat tag in /detections (april.launch.py's
apriltag_node, on the raw /camera/image_raw) with /camera/camera_info's intrinsics, as
apriltag_ros does -> /carpet_pose, in map. undistort_corners:=true would first undistort
the corners with camera_info's d (equidistant); compare the fit rms (--log-level
carpet_localization:=debug) before keeping it. The mat: 16 x 4 tags,
0.25 m apart, black squares 0.12 m, tag 0 at the origin (rosrider_image/floor/
mat_16x4_track.yaml). The fusion with odometry, and map -> odom, are carpet_driver's
(loop.launch.py), which localizes idle as well.
'''
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    carpet_localization = Node(
        package='rosrider_image',
        executable='carpet_localization.py',
        name='carpet_localization',
        parameters=[{
            'nx': 16, 'ny': 4, 'pitch': 0.25, 'tag_size': 0.12,
            'undistort_corners': False,                  # K only, like apriltag_ros
            'use_sim_time': False,
        }],
        remappings=[('camera_info', '/camera/camera_info')],
        output='screen',
        emulate_tty=True,
    )

    return LaunchDescription([
        carpet_localization,
    ])
