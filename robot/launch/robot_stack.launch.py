"""RDK X5 real-robot bringup: hardware, BPU person mask, fusion, SLAM, Nav2, safety."""
from pathlib import Path
from tempfile import NamedTemporaryFile
import yaml

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import AnyLaunchDescriptionSource, PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode

HERE = Path(__file__).resolve().parent
ROBOT = HERE.parent
CFG = ROBOT / 'config'
SCRIPTS = ROBOT / 'scripts'
NAV = str(CFG / 'nav2_rdk.yaml')
IPC = [{'use_intra_process_comms': True}]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='mapping', choices=['mapping', 'localization']),
        DeclareLaunchArgument('map_file', default_value='/home/wheeltec/maps/lab_map'),
        DeclareLaunchArgument('enable_hardware', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('enable_bpu', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('explore_autostart', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('visual_slam', default_value=EnvironmentVariable(
            'WHEELTEC_VISUAL_SLAM', default_value='false'), choices=['true', 'false']),
        OpaqueFunction(function=stack),
    ])


def _has_pkg(name):
    try:
        get_package_share_directory(name)
        return True
    except PackageNotFoundError:
        return False


def _adapt_stvl_offline(cfg_paths):
    """If spatio_temporal_voxel_layer is not installed (offline hotspot deploy), fall back to built-in ObstacleLayer."""
    if _has_pkg('spatio_temporal_voxel_layer'):
        return cfg_paths
    adapted = []
    for path in cfg_paths:
        data = yaml.safe_load(Path(path).read_text())
        changed = False
        for scope in ('local_costmap', 'global_costmap'):
            block = data.get(scope, {}).get(scope, {}).get('ros__parameters', {})
            stvl = block.get('stvl_layer')
            if isinstance(stvl, dict):
                decay = float(stvl.get('voxel_decay', 4.0))
                astra = dict(stvl.get('astra', {}))
                if astra:
                    astra.setdefault('observation_persistence', min(decay, 8.0))
                    astra.pop('clear_after_reading', None)
                    block['stvl_layer'] = {
                        'plugin': 'nav2_costmap_2d::ObstacleLayer',
                        'observation_sources': 'astra',
                        'astra': astra,
                    }
                else:
                    block['stvl_layer'] = {'observation_persistence': min(decay, 8.0)}
                changed = True
        if changed:
            tmp = NamedTemporaryFile(mode='w', suffix='.yaml', prefix='nav2_offline_', delete=False)
            yaml.safe_dump(data, tmp)
            tmp.close()
            adapted.append(tmp.name)
        else:
            adapted.append(path)
    return adapted


def stack(context):
    localize = LaunchConfiguration('mode').perform(context) == 'localization'
    prefix = LaunchConfiguration('map_file').perform(context)
    if localize and not prefix:
        raise ValueError('localization requires map_file:=<saved map prefix>')
    hw = IfCondition(LaunchConfiguration('enable_hardware')).evaluate(context)
    bpu = IfCondition(LaunchConfiguration('enable_bpu')).evaluate(context)
    explore_autostart = IfCondition(LaunchConfiguration('explore_autostart')).evaluate(context)

    visual = IfCondition(LaunchConfiguration('visual_slam', default='false')).evaluate(context)
    actions = []
    if visual:
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(HERE / 'visual_slam.launch.py')),
            launch_arguments={'camera': 'astra', 'use_sim_time': 'false'}.items()))
    if hw:
        wheeltec_share = Path(get_package_share_directory('turn_on_wheeltec_robot')) / 'launch'
        for name in ('base_serial.launch.py', 'robot_mode_description.launch.py', 'wheeltec_lidar.launch.py'):
            actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(str(wheeltec_share / name))))
        actions.append(Node(
            package='robot_localization', executable='ekf_node', name='ekf_filter_node',
            parameters=[str(CFG / 'ekf_rdk.yaml')] + ([{'odom1': '/vision/vo'}] if visual else []),
            remappings=[('odometry/filtered', '/odom_combined')],
        ))
        astra_share = Path(get_package_share_directory('astra_camera')) / 'launch'
        actions.append(IncludeLaunchDescription(
            AnyLaunchDescriptionSource(str(astra_share / 'astra_pro.launch.xml')),
            launch_arguments={
                'depth_width': '320', 'depth_height': '240', 'depth_fps': '30',
                'color_width': '640', 'color_height': '480', 'color_fps': '30',
                'uvc_camera_format': 'mjpeg', 'uvc_product_id': '0x0501',
                'enable_ir': 'false', 'enable_point_cloud': 'false',
            }.items(),
        ))

    # The board Web bridge consumes compressed RGB even with detection disabled.
    native_bpu = bpu and _has_pkg('mono2d_body_detection') and _has_pkg('hobot_codec')
    if hw or native_bpu:
        actions.append(Node(
            package='image_transport', executable='republish', name='republish_color_compressed',
            arguments=['raw', 'compressed'],
            remappings=[('in', '/camera/color/image_raw'),
                        ('out/compressed', '/camera/color/image_raw/compressed')],
            parameters=[{'format': 'jpeg', 'jpeg_quality': 60}],
        ))
    if bpu:
        if native_bpu:
            actions.append(Node(
                package='hobot_codec', executable='hobot_codec_republish', name='hobot_codec_bpu_nv12',
                parameters=[{
                    'channel': 1, 'in_mode': 'ros', 'in_format': 'jpeg',
                    'out_mode': 'shared_mem', 'out_format': 'nv12',
                    'sub_topic': '/image_jpeg', 'pub_topic': '/hbmem_img',
                    'input_framerate': 10, 'output_framerate': 10, 'dump_output': False,
                }],
                arguments=['--ros-args', '--log-level', 'error'],
            ))
            actions.append(ExecuteProcess(
                cmd=['/opt/tros/humble/lib/mono2d_body_detection/mono2d_body_detection',
                     '--ros-args', '-p', 'ai_msg_pub_topic_name:=/hobot_mono2d_body_detection',
                     '--log-level', 'warn'],
                cwd='/home/wheeltec',
                output='screen',
            ))
        actions.append(ExecuteProcess(cmd=['python3', str(SCRIPTS / 'bpu_person_bridge.py')], output='screen'))

    filters = ['DynamicMaskNode', 'AstraObstacleFilterNode']
    if hw:
        filters.insert(0, 'StationaryImuNode')
    if not localize:
        filters.append('PoseGraphMapFuserNode')
    perception = ComposableNodeContainer(
        name='perception_container', namespace='', package='rclcpp_components',
        executable='component_container_mt', output='screen',
        composable_node_descriptions=[
            ComposableNode(
                package='wheeltec_fusion', plugin='wheeltec_fusion::' + cls,
                parameters=[{'use_sim_time': False, **(
                    {'confirm_thin_returns': True} if cls == 'PoseGraphMapFuserNode' else {})}],
                extra_arguments=IPC,
            )
            for cls in filters
        ],
    )

    if localize:
        slam = Node(
            package='slam_toolbox', executable='localization_slam_toolbox_node',
            parameters=[str(CFG / 'slam_localize_rdk.yaml'), {'map_file_name': prefix}],
            remappings=[('/map', '/map_slam_loc')],
        )
    else:
        slam = Node(
            package='wheeltec_slam', executable='motion_gated_slam',
            parameters=[str(CFG / 'slam_rdk.yaml')],
            remappings=[('/map', '/map_slam'),
                        ('/slam_toolbox/serialize_map', '/slam_toolbox/serialize_pose_graph')],
        )

    servers = [
        ('controller_server', 'nav2_controller', 'nav2_controller::ControllerServer'),
        ('planner_server', 'nav2_planner', 'nav2_planner::PlannerServer'),
        ('behavior_server', 'nav2_behaviors', 'behavior_server::BehaviorServer'),
        ('bt_navigator', 'nav2_bt_navigator', 'nav2_bt_navigator::BtNavigator'),
        ('map_saver_server', 'nav2_map_server', 'nav2_map_server::MapSaver'),
    ]
    configs = [NAV]
    transient = {'behavior_server', 'bt_navigator', 'map_saver_server'}
    overrides = {}
    if localize:
        configs.append(str(CFG / 'nav2_localize_rdk.yaml'))
        servers.insert(0, ('map_server', 'nav2_map_server', 'nav2_map_server::MapServer'))
        transient.add('map_server')
        overrides['map_server'] = [{'use_sim_time': False, 'yaml_filename': prefix + '.yaml'}]
        overrides['bt_navigator'] = [{'default_nav_to_pose_bt_xml': str(CFG / 'nav2_bt_stage2.xml')}]
    else:
        configs.append(str(CFG / 'explore_rdk.yaml'))

    configs = _adapt_stvl_offline(configs)

    components = [
        ComposableNode(
            name=name, package=package, plugin=plugin,
            parameters=configs + overrides.get(name, []),
            extra_arguments=[] if name in transient else IPC,
            remappings=[('cmd_vel', '/cmd_vel_nav')] if name in ('controller_server', 'behavior_server') else [],
        )
        for name, package, plugin in servers
    ]
    components.append(ComposableNode(
        package='nav2_lifecycle_manager', plugin='nav2_lifecycle_manager::LifecycleManager',
        name='lifecycle_manager_nav2', extra_arguments=IPC,
        parameters=[{'use_sim_time': False, 'autostart': True,
                     'node_names': ['collision_monitor'] + [s[0] for s in servers]}],
    ))
    nav = ComposableNodeContainer(
        name='nav2_container', namespace='', package='rclcpp_components',
        executable='component_container_isolated', output='screen',
        arguments=['--ros-args'] + [arg for cfg in configs for arg in ('--params-file', cfg)],
        composable_node_descriptions=components,
    )
    if _has_pkg('twist_mux'):
        mux = Node(
            package='twist_mux', executable='twist_mux', name='twist_mux',
            parameters=[str(CFG / 'twist_mux_rdk.yaml')],
            remappings=[('cmd_vel_out', '/cmd_vel_mux')],
        )
    else:
        mux = ExecuteProcess(cmd=['python3', str(SCRIPTS / 'twist_mux_fallback.py')], output='screen')
    monitor = Node(
        package='nav2_collision_monitor', executable='collision_monitor', name='collision_monitor',
        parameters=[str(CFG / 'collision_monitor_rdk.yaml')],
    )
    actions.extend([perception, slam, mux, monitor, nav])
    if localize:
        actions.append(Node(package='wheeltec_explore', executable='traffic_map',
                            parameters=[{'use_sim_time': False}]))
    else:
        actions.append(Node(
            package='wheeltec_explore', executable='explorer_node', name='explorer_node',
            parameters=[str(CFG / 'explore_rdk.yaml'), {
                'use_sim_time': False,
                'autostart': explore_autostart,
                'map_save_prefix': prefix,
            }],
        ))
    return actions
