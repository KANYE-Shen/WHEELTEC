"""Headless mini_4wd mapping, navigation and safety in Fortress."""
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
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
    args.append(DeclareLaunchArgument('unmasked_baseline', default_value='false'))
    world = IncludeLaunchDescription(PythonLaunchDescriptionSource(str(HERE / 'sim_world.launch.py')),
                                     launch_arguments={k: LaunchConfiguration(k) for k in defaults}.items())
    perception = ComposableNodeContainer(
        name='perception_container', namespace='', package='rclcpp_components',
        executable='component_container_mt', output='screen',
        composable_node_descriptions=[
            ComposableNode(package='wheeltec_fusion', plugin='wheeltec_fusion::'+cls,
                           parameters=[{'use_sim_time': True}], extra_arguments=IPC)
            for cls in ('DynamicMaskNode', 'AstraObstacleFilterNode', 'PoseGraphMapFuserNode')])
    slam = Node(package='wheeltec_slam', executable='motion_gated_slam',
                parameters=[str(CFG / 'slam_v2.yaml')], remappings=[('/map', '/map_slam')])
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
    components = [ComposableNode(
        name=name, package=package, plugin=plugin, parameters=[NAV],
        # Humble behavior and BT plugins create transient-local endpoints.
        extra_arguments=[] if name in ('behavior_server', 'bt_navigator') else IPC,
        remappings=[('cmd_vel', '/cmd_vel_nav')] if name in ('controller_server', 'behavior_server') else [])
        for name, package, plugin in servers]
    components.append(ComposableNode(
        package='nav2_lifecycle_manager', plugin='nav2_lifecycle_manager::LifecycleManager',
        name='lifecycle_manager_nav2', extra_arguments=IPC,
        parameters=[{'use_sim_time': True, 'autostart': True,
                     'node_names': ['collision_monitor'] + [s[0] for s in servers]}]))
    nav = ComposableNodeContainer(
        name='nav2_container', namespace='', package='rclcpp_components',
        executable='component_container_isolated', output='screen',
        arguments=['--ros-args', '--params-file', NAV], composable_node_descriptions=components)
    mux = Node(package='twist_mux', executable='twist_mux', name='twist_mux',
               parameters=[str(CFG / 'twist_mux.yaml')], remappings=[('cmd_vel_out', '/cmd_vel_mux')])
    monitor = Node(package='nav2_collision_monitor', executable='collision_monitor',
                   name='collision_monitor', parameters=[str(CFG / 'collision_monitor.yaml')])
    return LaunchDescription([*args, world, perception, slam, baseline, mux, monitor, nav])
