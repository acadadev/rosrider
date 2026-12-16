'''
Copyright (c) 2026 Acada Robotics and Can Altineller

carpet_localization: the robot's pose on the AprilTag floor. On the robot
(carpet_localization_upstart) with the defaults; the gazebo april worlds include it with use_sim_time:=true and their
rectified camera's camera_info.

carpet_localization fits the corners of every mat tag in /detections (april.launch.py's
apriltag_node, on the raw /camera/image_raw) with camera_info's intrinsics, as
apriltag_ros does -> /carpet_pose, in map. undistort_corners:=true would first undistort
the corners with camera_info's d (equidistant); compare the fit rms (--log-level
carpet_localization:=debug) before keeping it. max_rms_px rejects fits whose corners miss
by more than that on average: the robot's camera, fitted with K only, leaves 6-40 px (the
pose is still within a few cm), so the robot's default (50) all but turns it off; gazebo's
ideal camera fits under 3 px and passes 3. floor picks the grid: carpet (default) 21 x 11
tags, 0.25 m apart, black squares 0.10 m (rosrider_image/floor/floor_21x11_track.yaml); mat
16 x 4, 0.25 m apart, 0.12 m (mat_16x4_stadium.yaml); tag 0 at the origin on both. The
fusion with odometry, and map -> odom, are carpet_driver's (carpet_driver.launch.py), which
localizes idle as well.

Arguments: floor (carpet | mat), use_sim_time (false), camera_info_topic
(/camera/camera_info), undistort_corners (false), max_rms_px (50.0).
'''
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# floor -> (nx, ny, tag_size m); pitch 0.25 m on both
GRIDS = {'carpet': (21, 11, 0.10), 'mat': (16, 4, 0.12)}


def grid(k):
    return ParameterValue(PythonExpression([str({n: g[k] for n, g in GRIDS.items()}), "['",
                                            LaunchConfiguration('floor'), "']"]),
                          value_type=float if k == 2 else int)


def generate_launch_description():

    carpet_localization = Node(
        package='rosrider_image',
        executable='carpet_localization.py',
        name='carpet_localization',
        parameters=[{
            'nx': grid(0), 'ny': grid(1), 'pitch': 0.25, 'tag_size': grid(2),
            'undistort_corners': ParameterValue(LaunchConfiguration('undistort_corners'), value_type=bool),
            'max_rms_px': ParameterValue(LaunchConfiguration('max_rms_px'), value_type=float),
            'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
        }],
        remappings=[('camera_info', LaunchConfiguration('camera_info_topic'))],
        output='screen',
        emulate_tty=True,
    )

    return LaunchDescription([
        DeclareLaunchArgument('floor', default_value='carpet', choices=list(GRIDS),
                              description='carpet: 21 x 11, 0.10 m tags; mat: 16 x 4, 0.12 m tags'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('camera_info_topic', default_value='/camera/camera_info'),
        DeclareLaunchArgument('undistort_corners', default_value='false',
                              description='K only (false), like apriltag_ros; true: undistort the corners with d'),
        DeclareLaunchArgument('max_rms_px', default_value='50.0',
                              description='reject fits worse than this (px rms); gazebo: 3.0'),
        carpet_localization,
    ])
