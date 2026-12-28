"""Headless mini_4wd mapping, navigation and safety in Fortress."""
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode

HERE = Path(__file__).resolve().parent
CFG = HERE.parent / 'config'
NAV = str(CFG / 'nav2_v2.yaml')
IPC = [{'use_intra_process_comms': True}]


def generate_launch_description():
    defaults = dict(tier='tier1_thin_legs', gui='false', seed='0', camera_pitch_deg='0.0',
                    camera_pitch_error_deg='0.0', skid_noise='1.0', dropout='auto')
    args = [DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()]
    args.append(DeclareLaunchArgument('mode', default_value='mapping', choices=['mapping', 'localization']))
    args.append(DeclareLaunchArgument('visual_slam', default_value=EnvironmentVariable(
            'WHEELTEC_VISUAL_SLAM', default_value='false'), choices=['true', 'false']))
    args.append(DeclareLaunchArgument('map_file', default_value=''))
    args.append(DeclareLaunchArgument('unmasked_baseline', default_value='false'))
    args.append(DeclareLaunchArgument('explore', default_value='false'))
    args.append(DeclareLaunchArgument('explore_autostart', default_value='true'))
    args.append(DeclareLaunchArgument('map_save_prefix', default_value='/tmp/wheeltec_stage1'))
    args.append(DeclareLaunchArgument('explore_timeout_s', default_value='170.0'))
    world = IncludeLaunchDescription(PythonLaunchDescriptionSource(str(HERE / 'sim_world.launch.py')),
                                     launch_arguments={k: LaunchConfiguration(k) for k in defaults}.items())
    vision = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(HERE.parents[1] / 'robot/launch/visual_slam.launch.py')),
        condition=IfCondition(LaunchConfiguration('visual_slam')),
        launch_arguments={'camera': 'fortress', 'use_sim_time': 'true'}.items())
    return LaunchDescription([*args, world, vision, OpaqueFunction(function=stack)])


def stack(context):
    localize = LaunchConfiguration('mode').perform(context) == 'localization'
    prefix = LaunchConfiguration('map_file').perform(context)
    if localize and not prefix:
        raise ValueError('localization requires map_file:=<saved map prefix>')
    filters = ['DynamicMaskNode', 'AstraObstacleFilterNode']
    if not localize:
        filters.append('PoseGraphMapFuserNode')
    explore = not localize and IfCondition(LaunchConfiguration('explore')).evaluate(context)
    explorer = Node(package='wheeltec_explore', executable='explorer_node', name='explorer_node',
                    condition=IfCondition(LaunchConfiguration('explore')),
                    parameters=[str(CFG / 'explore_v2.yaml'), {'use_sim_time': True,
                                'autostart': IfCondition(LaunchConfiguration('explore_autostart')).evaluate(context),
                                'explore_timeout_s': LaunchConfiguration('explore_timeout_s'),
                                'map_save_prefix': LaunchConfiguration('map_save_prefix')}])
    perception = ComposableNodeContainer(
        name='perception_container', namespace='', package='rclcpp_components',
        executable='component_container_mt', output='screen',
        composable_node_descriptions=[
            ComposableNode(package='wheeltec_fusion', plugin='wheeltec_fusion::'+cls,
                           parameters=[{'use_sim_time': True, **(
                               {'confirm_thin_returns': explore}
                               if cls == 'PoseGraphMapFuserNode' else {})}], extra_arguments=IPC)
            for cls in filters])
    remaps = [('/map', '/map_slam'),
              ('/slam_toolbox/serialize_map', '/slam_toolbox/serialize_pose_graph')]
    slam = Node(package='wheeltec_slam', executable='motion_gated_slam',
                parameters=[str(CFG / 'slam_v2.yaml')], remappings=remaps)
    if localize:
        slam = Node(package='slam_toolbox', executable='localization_slam_toolbox_node',
                    parameters=[str(CFG / 'slam_localize_v2.yaml'), {'map_file_name': prefix}],
                    remappings=[('/map', '/map_slam_loc')])
    # Independent control on the same scan stream. Never broadcast a second map TF.
    baseline = Node(package='wheeltec_slam', executable='motion_gated_slam', namespace='baseline',
                    condition=IfCondition(LaunchConfiguration('unmasked_baseline')),
                    parameters=[str(CFG / 'slam_v2.yaml'), {'scan_topic': '/scan',
                                'transform_publish_period': 0.0, 'map_name': '/map_unmasked'}],
                    remappings=[('map', '/map_unmasked'), ('/map', '/map_unmasked')])
    servers = [
        ('controller_server', 'nav2_controller', 'nav2_controller::ControllerServer'),
        ('planner_server', 'nav2_planner', 'nav2_planner::PlannerServer'),
        ('behavior_server', 'nav2_behaviors', 'behavior_server::BehaviorServer'),
        ('bt_navigator', 'nav2_bt_navigator', 'nav2_bt_navigator::BtNavigator'),
        ('map_saver_server', 'nav2_map_server', 'nav2_map_server::MapSaver')]
    configs = [NAV]
    transient = {'behavior_server', 'bt_navigator', 'map_saver_server'}
    if explore:
        configs.append(str(CFG / 'explore_v2.yaml'))
    overrides = {}
    if localize:
        configs.append(str(CFG / 'nav2_localize_v2.yaml'))
        servers.insert(0, ('map_server', 'nav2_map_server', 'nav2_map_server::MapServer'))
        transient.add('map_server')
        overrides['map_server'] = [{'use_sim_time': True, 'yaml_filename': prefix+'.yaml'}]
        # Replan + polite wait/clear yield without blind reverse or spin recoveries.
        overrides['bt_navigator'] = [{'default_nav_to_pose_bt_xml': str(CFG / 'nav2_bt_stage2.xml')}]
    components = [ComposableNode(
        name=name, package=package, plugin=plugin, parameters=configs + overrides.get(name, []),
        # These Humble components create transient-local endpoints.
        extra_arguments=[] if name in transient else IPC,
        remappings=[('cmd_vel', '/cmd_vel_nav')] if name in ('controller_server', 'behavior_server') else [])
        for name, package, plugin in servers]
    components.append(ComposableNode(
        package='nav2_lifecycle_manager', plugin='nav2_lifecycle_manager::LifecycleManager',
        name='lifecycle_manager_nav2', extra_arguments=IPC,
        parameters=[{'use_sim_time': True, 'autostart': True,
                     'node_names': ['collision_monitor'] + [s[0] for s in servers]}]))
    # On Humble the behavior server unloads its plugins before LifecycleNode
    # releases their publisher weak refs. Keep those libraries mapped until
    # this container exits. The isolated executor also needs rclcpp_components >=16.0.22.
    preload = 'libnav2_spin_behavior.so libnav2_back_up_behavior.so libnav2_wait_behavior.so'
    nav = ComposableNodeContainer(
        name='nav2_container', namespace='', package='rclcpp_components',
        executable='component_container_isolated', output='screen',
        additional_env={'LD_PRELOAD': (context.environment.get('LD_PRELOAD', '') + ' ' + preload).strip()},
        arguments=['--ros-args'] + [arg for cfg in configs for arg in ('--params-file', cfg)],
        composable_node_descriptions=components)
    mux = Node(package='twist_mux', executable='twist_mux', name='twist_mux',
               parameters=[str(CFG / 'twist_mux.yaml')], remappings=[('cmd_vel_out', '/cmd_vel_mux')])
    monitor = Node(package='nav2_collision_monitor', executable='collision_monitor',
                   name='collision_monitor', parameters=[str(CFG / 'collision_monitor.yaml')])
    if localize:
        traffic = Node(package='wheeltec_explore', executable='traffic_map',
                       parameters=[{'use_sim_time': True}])
        return [perception, slam, mux, monitor, traffic, nav]
    return [perception, slam, baseline, mux, monitor, nav, explorer]
