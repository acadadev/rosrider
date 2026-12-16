'''
Copyright (c) 2026 Acada Robotics and Can Altineller

carpet_driver: drives the AprilTag floor's loop. On the robot (carpet_driver_upstart) with the defaults;
the gazebo april worlds include it with use_sim_time:=true and their odometry.

carpet_driver fuses /carpet_pose (carpet_localization.launch.py) with the odometry
(odom_topic: the wheels' /odom) -> /carpet/fused_pose and map -> odom, and drives the
floor's loop on /card/command. floor picks the track and the start spot: carpet (default)
rosrider_image/floor/floor_21x11_track.yaml, two lanes round the 21 x 11 carpet, the dock's
spots 1..8 off the top road, start and calibration on spot 1; mat mat_16x4_stadium.yaml,
one clockwise lane, two straights and two half circles, dock 0 beside it facing east.
track:= overrides the floor's track file. Words: start,
stop, estop, dock_N, speed_slow / speed_normal / speed_fast, calibrate_trim /
calibrate_spin. Idle it only localizes. It drives /cmd_vel_stack; twist_mux forwards it to
/cmd_vel, the joystick on /cmd_vel_joy taking priority. On the robot odom ->
base_footprint is rosrider_node's (BROADCAST_TF2 in param/duckiebot.yaml).

imu:=true: the pose runs on the wheels' distance and the IMU's heading (imu_topic,
/imu/data, the FXIMU2 on duckiebot: fximu2_upstart) instead of the wheels alone. Off by
default: without it everything is as before. See carpet_driver.py.

The robot and gazebo differ in two things, so they are arguments with the robot's
defaults (the april worlds pass gazebo's):
  fix_alpha    how far each tag fix pulls the fused pose while moving. The robot's fixes
               (its lens not modelled) jump 1-6 cm as tags come into and leave view, at
               the camera's 10 Hz: 0.2 (~0.5 s time constant) rides over them. Gazebo's
               are exact: 0.5. Standing still the fixes do not jump: fix_alpha_still,
               0.5 on both.
  pivot_w_min  the slowest turn on the spot (rad/s), at the end of a pivot. The robot's
               gear motors stall below a few rpm, and the board kicks them off (STATIC_KICK)
               only above SCV_LATCH_THRESHOLD, 1.37 rad/s here: 1.5. Gazebo: 0.25.
  pivot_lead_sec  how long a turn on the spot coasts on after w = 0: the pivot stops that
               much early. Gazebo's motors lag: 0.3. The robot's odometry shows the turn
               rate at once, and a lead overshoots there: 0.0.
  pivot_tol_deg  a turn on the spot is done within this of its heading. The robot's motors
               cannot turn by a degree or two (they stall below pivot_w_min, and
               pivot_w_min turns more than that in a step), and its fixes jump
               a degree or two standing still: 6.0. Gazebo: 1.5.
  k_lateral, k_heading  the steering's feedback on the lane (1/m^2 and 1/m, times v):
               32 and 14 on the robot, on the carpet: about critically damped (25 and 6 were gazebo's first tune).

Arguments: use_sim_time (false), odom_topic (/odom), fix_alpha (0.2), pivot_w_min (1.5),
pivot_lead_sec (0.0), pivot_tol_deg (6.0), k_lateral (32.0), k_heading (14.0).

  ros2 topic pub --once /card/command std_msgs/msg/String "{data: start}"
'''

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


# floor -> its track file and the spot the robot starts on and calibrates from
TRACKS = {'carpet': 'floor_21x11_track.yaml', 'mat': 'mat_16x4_stadium.yaml'}
SPOTS = {'carpet': 1, 'mat': 0}


def generate_launch_description():

    spot = ParameterValue(PythonExpression([str(SPOTS), "['", LaunchConfiguration('floor'), "']"]),
                          value_type=int)

    pkg_rosrider_image = get_package_share_directory('rosrider_image')

    carpet_driver = Node(
        package='rosrider_image',
        executable='carpet_driver.py',
        name='carpet_driver',
        parameters=[{
            'track_file': PathJoinSubstitution([pkg_rosrider_image, 'floor', PythonExpression([
                "'", LaunchConfiguration('track'), "' or ", str(TRACKS), "['", LaunchConfiguration('floor'), "']"])]),
            'odom_topic': LaunchConfiguration('odom_topic'),
            'imu_topic': PythonExpression(["'", LaunchConfiguration('imu_topic'), "' if '",
                                           LaunchConfiguration('imu'), "'.lower() == 'true' else ''"]),
            'cmd_topic': '/cmd_vel_stack',
            'start_spot': spot, 'calibrate_spot': spot,  # carpet: spot 1; mat: dock 0
            'speed_v_max': [0.2, 0.3, 0.4],              # m/s: speed_slow / _normal / _fast
            'w_max': 4.0,                                # the mat's r 0.125 m turns at 0.4 m/s take 3.2 rad/s
            'control_hz': 20.0,                          # steering; /odom (UPDATE_RATE, 10 Hz) is carried between
            'fix_alpha': ParameterValue(LaunchConfiguration('fix_alpha'), value_type=float),
            'pivot_w_min': ParameterValue(LaunchConfiguration('pivot_w_min'), value_type=float),
            'pivot_lead_sec': ParameterValue(LaunchConfiguration('pivot_lead_sec'), value_type=float),
            'pivot_tol_deg': ParameterValue(LaunchConfiguration('pivot_tol_deg'), value_type=float),
            'k_lateral': ParameterValue(LaunchConfiguration('k_lateral'), value_type=float),
            'k_heading': ParameterValue(LaunchConfiguration('k_heading'), value_type=float),
            'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
        }],
        output='screen',
        emulate_tty=True,
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('odom_topic', default_value='/odom'),
        DeclareLaunchArgument('floor', default_value='carpet', choices=list(TRACKS),
                              description='carpet: floor_21x11_track.yaml, spot 1; mat: mat_16x4_stadium.yaml, dock 0'),
        DeclareLaunchArgument('track', default_value='',
                              description="track file in rosrider_image/floor; '' = the floor's"),
        DeclareLaunchArgument('imu', default_value='false',
                              description='heading from the IMU (imu_topic), distance from the wheels'),
        DeclareLaunchArgument('imu_topic', default_value='/imu/data'),
        DeclareLaunchArgument('fix_alpha', default_value='0.2',
                              description='pull of each tag fix on the pose; gazebo: 0.5'),
        DeclareLaunchArgument('pivot_w_min', default_value='1.5',
                              description='slowest turn on the spot, rad/s; gazebo: 0.25'),
        DeclareLaunchArgument('pivot_lead_sec', default_value='0.0',
                              description='a pivot coasts on this long after w = 0; gazebo: 0.3'),
        DeclareLaunchArgument('pivot_tol_deg', default_value='6.0',
                              description='a pivot is done within this many degrees; gazebo: 1.5'),
        DeclareLaunchArgument('k_lateral', default_value='32.0',
                              description='steering feedback on the lateral error'),
        DeclareLaunchArgument('k_heading', default_value='14.0',
                              description='steering feedback on the heading error'),
        carpet_driver,
    ])
