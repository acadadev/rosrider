import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml

ROBOT_MODEL = os.environ['ROBOT_MODEL']

# nav2_bringup's navigation_launch.py, minus the docking server: it is
# hard-wired there (no argument to turn it off) and we do not dock.
# (package, executable / node name, cmd_vel goes to cmd_vel_nav)
NAV2_NODES = [
    ('nav2_controller', 'controller_server', True),
    ('nav2_smoother', 'smoother_server', False),
    ('nav2_planner', 'planner_server', False),
    ('nav2_route', 'route_server', False),
    ('nav2_behaviors', 'behavior_server', True),
    ('nav2_bt_navigator', 'bt_navigator', False),
    ('nav2_waypoint_follower', 'waypoint_follower', False),
    ('nav2_velocity_smoother', 'velocity_smoother', True),
    ('nav2_collision_monitor', 'collision_monitor', False),
]
# bring-up order used by the lifecycle manager (same as nav2_bringup)
LIFECYCLE_NODES = [
    'controller_server', 'smoother_server', 'planner_server', 'route_server',
    'behavior_server', 'velocity_smoother', 'collision_monitor',
    'bt_navigator', 'waypoint_follower',
]


def generate_launch_description():

    pkg_rosrider_nav = get_package_share_directory('rosrider_nav')

    params_file = LaunchConfiguration('params_file', default=os.path.join(pkg_rosrider_nav, 'param', 'nav2_params_' + ROBOT_MODEL + '.yaml'))
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    autostart = LaunchConfiguration('autostart', default='true')
    use_respawn = LaunchConfiguration('use_respawn', default='false')
    log_level = LaunchConfiguration('log_level', default='info')

    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=params_file,
            root_key='',
            param_rewrites={'autostart': autostart},
            convert_types=True,
        ),
        allow_substs=True,
    )
    remappings = [('/tf', 'tf'), ('/tf_static', 'tf_static')]

    nodes = [
        Node(
            package=package,
            executable=name,
            name=name,
            output='screen',
            respawn=use_respawn,
            respawn_delay=2.0,
            parameters=[configured_params],
            arguments=['--ros-args', '--log-level', log_level],
            remappings=remappings + ([('cmd_vel', 'cmd_vel_nav')] if to_nav else []),
        )
        for package, name, to_nav in NAV2_NODES
    ]
    nodes.append(Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        output='screen',
        arguments=['--ros-args', '--log-level', log_level],
        parameters=[{'autostart': autostart}, {'node_names': LIFECYCLE_NODES}],
    ))

    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=params_file),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('autostart', default_value='true'),
        DeclareLaunchArgument('use_respawn', default_value='false'),
        DeclareLaunchArgument('log_level', default_value='info'),
        SetEnvironmentVariable('RCUTILS_LOGGING_BUFFERED_STREAM', '1'),
        SetParameter('use_sim_time', use_sim_time),
        *nodes,
    ])
