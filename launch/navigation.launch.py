"""Humble AMCL and single-goal Nav2; optionally start one fresh office simulation."""

from pathlib import Path
import math
from launch.substitution import Substitution

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml


class FloatLaunchValue(Substitution):
    """Keep whole-number CLI poses typed as doubles in RewrittenYaml."""
    def __init__(self, name):
        super().__init__()
        self.name = name

    def perform(self, context):
        value = float(LaunchConfiguration(self.name).perform(context))
        if not math.isfinite(value):
            raise ValueError(f'{self.name} must be finite')
        return repr(value)


def generate_launch_description():
    share = Path(get_package_share_directory('team13_simulation'))
    bringup = Path(get_package_share_directory('nav2_bringup'))
    trees = Path(get_package_share_directory('nav2_bt_navigator')) / 'behavior_trees'
    rewritten = RewrittenYaml(
        source_file=LaunchConfiguration('params_file'),
        param_rewrites={
            'set_initial_pose': LaunchConfiguration('set_initial_pose'),
            'amcl.ros__parameters.initial_pose.x': FloatLaunchValue('initial_x'),
            'amcl.ros__parameters.initial_pose.y': FloatLaunchValue('initial_y'),
            'amcl.ros__parameters.initial_pose.yaw': FloatLaunchValue('initial_yaw'),
            # Experiment knobs only (defaults keep nav2_office.yaml's 0.0). DWB rejects a
            # pure rotation when both limits are unmet; see docs for the 2026-11-22 trials.
            'controller_server.ros__parameters.FollowPath.min_speed_xy': FloatLaunchValue('min_speed_xy'),
            'controller_server.ros__parameters.FollowPath.min_speed_theta': FloatLaunchValue('min_speed_theta'),
        }, convert_types=True)
    configured = ParameterFile(rewritten, allow_substs=True)
    nodes = ['controller_server', 'planner_server', 'behavior_server',
             'bt_navigator', 'velocity_smoother']
    navigation = []
    for package, executable in [
        ('nav2_controller', 'controller_server'),
        ('nav2_planner', 'planner_server'),
        ('nav2_behaviors', 'behavior_server'),
        ('nav2_bt_navigator', 'bt_navigator'),
        ('nav2_velocity_smoother', 'velocity_smoother'),
    ]:
        remappings = []
        if executable in ('controller_server', 'behavior_server'):
            remappings = [('cmd_vel', '/cmd_vel_nav')]
        elif executable == 'velocity_smoother':
            remappings = [('cmd_vel', '/cmd_vel_nav'), ('cmd_vel_smoothed', '/cmd_vel')]
        parameters = [configured]
        if executable == 'bt_navigator':
            parameters.append({'default_nav_to_pose_bt_xml':
                               LaunchConfiguration('nav_to_pose_bt_xml'),
                               'default_server_timeout':
                               LaunchConfiguration('bt_server_timeout_ms')})
        if executable == 'controller_server':
            # rotation_shim:=false restores the original plain-DWB controller exactly.
            shim = LaunchConfiguration('rotation_shim')
            navigation.append(Node(
                package=package, executable=executable, name=executable,
                output='screen', remappings=remappings, condition=IfCondition(shim),
                parameters=parameters+[
                    str(share / 'config' / 'nav2_rotation_shim_overlay.yaml'),
                    {'FollowPath.forward_prune_distance':
                     FloatLaunchValue('dwb_forward_prune_distance')}]))
            navigation.append(Node(
                package=package, executable=executable, name=executable,
                output='screen', remappings=remappings, condition=UnlessCondition(shim),
                parameters=parameters))
            continue
        navigation.append(Node(
            package=package, executable=executable, name=executable,
            output='screen', parameters=parameters, remappings=remappings))
    navigation.append(Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_navigation', output='screen',
        parameters=[{'use_sim_time': True, 'autostart': True, 'node_names': nodes}]))
    return LaunchDescription([
        DeclareLaunchArgument('start_gazebo', default_value='false',
                              description='Start a fresh office simulation; false reuses one already running.'),
        DeclareLaunchArgument('gui', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('localization_only', default_value='false'),
        DeclareLaunchArgument('map', default_value=str(share / 'maps' / 'office_navigation.yaml')),
        DeclareLaunchArgument('params_file', default_value=str(share / 'config' / 'nav2_office.yaml')),
        DeclareLaunchArgument('set_initial_pose', default_value='true',
                              description='Use configured pose for fresh spawn; false requires RViz initial pose.'),
        DeclareLaunchArgument(
            'nav_to_pose_bt_xml',
            default_value=str(trees / 'navigate_to_pose_w_replanning_and_recovery.xml'),
            description='Nav2 default periodic 1 Hz replanning tree. The 2026-11-22 trial of '
                        'navigate_w_recovery_and_replanning_only_if_path_becomes_invalid.xml '
                        'gave no measurable improvement; kept selectable for reproduction.'),
        DeclareLaunchArgument(
            'rotation_shim', default_value='true',
            description='Wrap the unchanged DWB controller in the stock Humble '
                        'RotationShimController (config/nav2_rotation_shim_overlay.yaml); '
                        'false restores the original plain-DWB saved-map controller.'),
        DeclareLaunchArgument('min_speed_xy', default_value='0.0',
                              description='DWB experiment knob; configured value 0.0'),
        DeclareLaunchArgument('min_speed_theta', default_value='0.0',
                              description='DWB experiment knob; configured value 0.0. '
                                          '0.15 (with min_speed_xy 0.005) removed sub-deadband '
                                          'stalls but caused left/right dithering in testing.'),
        DeclareLaunchArgument(
            'bt_server_timeout_ms', default_value='100',
            description='bt_navigator default_server_timeout (integer ms, simulation time): how long a '
                        'BT action node waits for a server to acknowledge a goal before failing. '
                        '100 (2026-11-23) stops spurious failures/recoveries on the loaded VM; '
                        '20 (nav2_office.yaml / Nav2 default) reproduces the earlier behavior.'),
        DeclareLaunchArgument(
            'dwb_forward_prune_distance', default_value='0.5',
            description='Shim mode only: DWB forward_prune_distance (m). 0.5 keeps the '
                        'GoalDist/GoalAlign local goal before a doorway hairpin (2026-11-23); '
                        '2.0 (Humble default) reproduces the earlier behavior.'),
        DeclareLaunchArgument('initial_x', default_value='0.0'),
        DeclareLaunchArgument('initial_y', default_value='0.0'),
        DeclareLaunchArgument('initial_yaw', default_value='0.0'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch' / 'gazebo_robot.launch.py')),
            condition=IfCondition(LaunchConfiguration('start_gazebo')),
            launch_arguments={'gui': LaunchConfiguration('gui'),
                              'world': str(share / 'worlds' / 'office.world')}.items()),
        # Installed Humble launch owns map_server, AMCL and their lifecycle manager.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(bringup / 'launch' / 'localization_launch.py')),
            launch_arguments={
                'namespace': '', 'map': LaunchConfiguration('map'),
                'params_file': rewritten, 'use_sim_time': 'true',
                'autostart': 'true', 'use_composition': 'False', 'use_respawn': 'False',
            }.items()),
        GroupAction(actions=navigation,
                    condition=UnlessCondition(LaunchConfiguration('localization_only'))),
        Node(package='rviz2', executable='rviz2', name='navigation_rviz', output='screen',
             arguments=['-d', str(share / 'rviz' / 'navigation.rviz')],
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
