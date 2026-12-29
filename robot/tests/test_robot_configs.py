"""Offline M5 checks. Construct launch descriptions, never start ROS processes."""
import importlib.util
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import patch
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import yaml

ROBOT = Path(__file__).resolve().parents[1]
CFG = ROBOT / 'config'
SIM = ROBOT.parent / 'sim/config'


def load_module(path):
    spec = importlib.util.spec_from_file_location(path.stem, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def roi(kind, confidence, x=200, y=80, width=200, height=240):
    return NS(type=kind, confidence=confidence,
              rect=NS(x_offset=x, y_offset=y, width=width, height=height))


def test_bpu_scales_person_and_samples_only_inner_half():
    convert = load_module(ROBOT / 'scripts/bpu_person_bridge.py').targets_to_boxes
    depth = np.full((240, 320), 3900, np.uint16)
    depth[70:130, 125:175] = 1430
    depth[70:100, 125:155] = 0
    depth[100:115, 125:155] = 5000
    depth[115:120, 125:155] = 420
    targets = [NS(type='person', rois=[roi('body', .9), roi('face', .98)]),
               NS(type='person', rois=[roi('person', .44)]), NS(type='car', rois=[])]
    assert convert(targets, depth, (640, 480)) == [
        dict(u1=94, v1=34, u2=205, v2=165, score=.9, depth_m=1.43)]
    depth[70:130, 125:175] = 0
    assert not convert(targets, depth, (640, 480))


def test_bpu_edges_and_score_threshold():
    convert = load_module(ROBOT / 'scripts/bpu_person_bridge.py').targets_to_boxes
    depth = np.full((240, 320), 550, np.uint16)
    depth[-20:, -20:] = 4500
    targets = [NS(type='person', rois=[roi('person', .45, 0, 0, 40, 40),
                                      roi('body', .8, 1240, 920, 80, 80),
                                      roi('body', .8, 1300, 100, 80, 80)])]
    assert convert(targets, depth, (1280, 960), pad_px=2) == [
        dict(u1=0, v1=0, u2=11, v2=11, score=.45, depth_m=.55),
        dict(u1=308, v1=228, u2=319, v2=239, score=.8, depth_m=4.5)]


def config(name):
    return yaml.safe_load((CFG / (name + '_rdk.yaml')).read_text())


def params(data, name):
    node = data[name]
    return node.get(name, node)['ros__parameters']


def test_all_robot_yaml_uses_wall_time():
    expected = {'ekf', 'slam', 'slam_localize', 'nav2', 'nav2_localize', 'explore',
                'twist_mux', 'collision_monitor'}
    assert {p.stem for p in CFG.glob('*.yaml')} == {n + '_rdk' for n in expected}
    for name in expected:
        data = config(name)
        assert data
        for node in data:
            assert params(data, node)['use_sim_time'] is False, (name, node)


def test_frames_motion_and_safety_chain():
    ekf = params(config('ekf'), 'ekf_filter_node')
    assert (ekf['frequency'], ekf['odom_frame'], ekf['base_link_frame']) == (
        30., 'odom_combined', 'base_footprint')
    assert (ekf['odom0'], ekf['imu0']) == ('/odom', '/imu/stationary_corrected')
    assert np.flatnonzero(ekf['odom0_config']).tolist() == [6, 7]
    assert np.flatnonzero(ekf['imu0_config']).tolist() == [5, 11]
    for name, mode in [('slam', 'mapping'), ('slam_localize', 'localization')]:
        slam = params(config(name), '/**')
        assert (slam['mode'], slam['scan_topic']) == (mode, '/scan_static')
    explore = params(config('explore'), 'explorer_node')
    assert not explore['autostart'] and explore['auto_save']
    assert explore['map_save_prefix'] == '/home/wheeltec/maps/lab_map'
    mux = params(config('twist_mux'), 'twist_mux')
    assert (mux['locks']['e_stop']['priority'] > mux['topics']['teleop']['priority']
            > mux['topics']['navigation']['priority'])
    monitor = params(config('collision_monitor'), 'collision_monitor')
    assert (monitor['cmd_vel_in_topic'], monitor['cmd_vel_out_topic']) == ('/cmd_vel_mux', '/cmd_vel')


def test_sim_real_speed_and_costmaps():
    for name in ('nav2', 'explore', 'nav2_localize'):
        sim = yaml.safe_load((SIM / (name + '_v2.yaml')).read_text())
        for data, speed in [(config(name), (.45, 1.20, 3.5)),
                            (sim, (.38, 1., 3.5) if name == 'nav2' else (.45, 1.20, 3.5))]:
            follow = params(data, 'controller_server')['FollowPath']
            assert (follow['desired_linear_vel'], follow['rotate_to_heading_angular_vel'],
                    follow['max_angular_accel']) == speed
    nav, loc = config('nav2'), config('nav2_localize')
    follow = params(nav, 'controller_server')['FollowPath']
    assert follow['plugin'].endswith('RotationShimController')
    assert follow['primary_controller'].endswith('RegulatedPurePursuitController')
    for name in ('local_costmap', 'global_costmap'):
        base, stage2 = params(nav, name), params(loc, name)
        assert not base['always_send_full_costmap']
        assert yaml.safe_load(base['footprint']) == [
            [-.15, -.118], [-.15, .119], [.146, .119], [.146, -.118]]
        assert {'static_layer', 'obstacle_layer', 'stvl_layer'} <= set(stage2['plugins'])
        stvl = {**base.get('stvl_layer', {}), **stage2['stvl_layer']}
        assert stvl['astra']['clearing'] is False
        assert stvl['astra']['topic'] == ('/fusion/obstacle_points' if name == 'local_costmap'
                                          else '/fusion/static_points')
    assert params(loc, 'planner_server')['GridBased']['plugin'].endswith('SmacPlanner2D')


def test_slam_motion_gate_and_localization_contract():
    for path, paused in [(CFG/'slam_rdk.yaml', True), (SIM/'slam_v2.yaml', False)]:
        slam = params(yaml.safe_load(path.read_text()), '/**')
        assert slam.get('start_paused', False) is paused
        assert slam['minimum_travel_distance'] == 0.
        assert slam['stationary_keyframe_distance'] == .03 and slam['minimum_travel_heading'] == .1
        assert slam['scan_queue_size'] == 3
        assert slam['transform_timeout'] == .25
        # Lab: avoid jumping across a whole repeated furniture bay on closure.
        assert slam.get('do_loop_closing', True)
        assert slam['loop_search_space_dimension'] == 2.0
        # Only the simulated EKF has measured sub-0.05 degree yaw P95 here.
        assert slam.get('angle_variance_penalty', 1.) == (1. if paused else .01)
    # slam_toolbox reconfigures the mapper after deserialization.
    for path in (CFG/'slam_localize_rdk.yaml', SIM/'slam_localize_v2.yaml'):
        localize = params(yaml.safe_load(path.read_text()), '/**')
        assert localize.get('do_loop_closing', True)
        assert localize.get('loop_search_space_dimension', 8.) == 2.
    for folder in (ROBOT, SIM.parent):
        tree = ET.parse(folder/'config/nav2_bt_stage2.xml')
        assert float(tree.find('.//RateController').get('hz')) == 2.
        assert tree.find('.//Wait') is not None
        assert tree.find('.//Spin') is None and tree.find('.//BackUp') is None
        assert '--require-posegraph' in (folder/f'run_{folder.name}_ui.sh').read_text()


def test_rdk_mapping_ack_wait_does_not_extend_tf_or_goal_timeouts():
    nav, mapping = config('nav2'), config('explore')
    assert params(mapping, 'bt_navigator')['default_server_timeout'] == 80  # ms
    assert 'default_server_timeout' not in params(nav, 'bt_navigator')
    assert params(nav, 'controller_server')['FollowPath']['transform_tolerance'] == .4
    explorer = params(mapping, 'explorer_node')
    assert (explorer['no_progress_timeout_s'], explorer['goal_timeout_s']) == (8., 30.)


@pytest.mark.parametrize('mode', ['mapping', 'localization'])
def test_launch_structure_without_hardware(mode):
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument
    from launch.utilities import perform_substitutions
    from launch_ros.actions import ComposableNodeContainer, Node

    launch = load_module(ROBOT / 'launch/robot_stack.launch.py')
    description = launch.generate_launch_description()
    args = {a.name for a in description.entities if isinstance(a, DeclareLaunchArgument)}
    assert {'mode', 'map_file', 'enable_hardware', 'enable_bpu', 'explore_autostart'} <= args
    ctx = LaunchContext()
    ctx.launch_configurations.update(mode=mode, map_file='/tmp/demo', enable_hardware='false',
                                     enable_bpu='false', explore_autostart='false')
    with (patch.object(launch, '_has_pkg', return_value=True),
          patch.object(launch, 'ComposableNodeContainer', wraps=ComposableNodeContainer) as create):
        nodes = launch.stack(ctx)
    executables = {n.node_executable for n in nodes if isinstance(n, Node)}
    assert {'component_container_isolated', 'twist_mux', 'collision_monitor'} <= executables
    assert 'ekf_node' not in executables
    plugins = {perform_substitutions(ctx, component.node_plugin)
               for call in create.call_args_list
               for component in call.kwargs['composable_node_descriptions']}
    assert {'nav2_controller::ControllerServer', 'wheeltec_fusion::DynamicMaskNode',
            'wheeltec_fusion::AstraObstacleFilterNode'} <= plugins
    assert 'wheeltec_fusion::StationaryImuNode' not in plugins
    mapping = mode == 'mapping'
    assert ('explorer_node' in executables) == mapping
    assert ('traffic_map' in executables) != mapping
    assert ('motion_gated_slam' in executables) == mapping
    assert ('wheeltec_fusion::PoseGraphMapFuserNode' in plugins) == mapping
    assert ('localization_slam_toolbox_node' in executables) != mapping
    assert ('nav2_map_server::MapServer' in plugins) != mapping


@pytest.mark.parametrize('mode', ['mapping', 'localization'])
def test_hardware_imu_correction_feeds_the_only_ekf(mode):
    from launch import LaunchContext
    from launch.utilities import perform_substitutions
    from launch_ros.actions import ComposableNodeContainer, Node

    launch = load_module(ROBOT / 'launch/robot_stack.launch.py')
    ctx = LaunchContext()
    ctx.launch_configurations.update(mode=mode, map_file='/tmp/demo', enable_hardware='true',
                                     enable_bpu='false', explore_autostart='false')
    with (patch.object(launch, '_has_pkg', return_value=True),
          patch.object(launch, 'get_package_share_directory', return_value='/opt/mock'),
          patch.object(launch, 'ComposableNodeContainer', wraps=ComposableNodeContainer) as containers):
        actions = launch.stack(ctx)
    assert sum(isinstance(n, Node) and n.node_executable == 'ekf_node' for n in actions) == 1
    owners = [call.kwargs['name'] for call in containers.call_args_list
              for component in call.kwargs['composable_node_descriptions']
              if perform_substitutions(ctx, component.node_plugin) == 'wheeltec_fusion::StationaryImuNode']
    assert owners == ['perception_container']


@pytest.mark.parametrize('name', ['twist_mux', 'collision_monitor'])
def test_sim_and_hardware_share_safety_policy(name):
    sim = params(yaml.safe_load((SIM / (name+'.yaml')).read_text()), name)
    real = params(config(name), name)
    assert sim.pop('use_sim_time') is True and real.pop('use_sim_time') is False
    assert sim == real


@pytest.mark.parametrize('bpu, installed', [(False, False), (True, False), (True, True)])
def test_compressed_preview_is_independent_of_detector(bpu, installed):
    from launch import LaunchContext
    from launch_ros.actions import Node

    launch = load_module(ROBOT / 'launch/robot_stack.launch.py')
    ctx = LaunchContext()
    ctx.launch_configurations.update(mode='mapping', map_file='/tmp/demo', enable_hardware='true',
                                     enable_bpu=str(bpu).lower(), explore_autostart='false')
    packages = {'twist_mux', 'spatio_temporal_voxel_layer'}
    if installed:
        packages.update(('mono2d_body_detection', 'hobot_codec'))
    with (patch.object(launch, '_has_pkg', side_effect=packages.__contains__),
          patch.object(launch, 'get_package_share_directory', return_value='/opt/mock'),
          patch.object(launch, 'IncludeLaunchDescription') as include,
          patch.object(launch, 'Node', wraps=Node) as create):
        launch.stack(ctx)  # Construct the graph; don't execute any of its nodes.
    camera = dict(include.call_args.kwargs['launch_arguments'])
    assert (camera['color_fps'], camera['depth_fps'], camera['uvc_camera_format']) == ('30', '30', 'mjpeg')
    nodes = [call.kwargs for call in create.call_args_list]
    preview = [n for n in nodes if n.get('name') == 'republish_color_compressed']
    assert len(preview) == 1
    assert dict(preview[0]['remappings']) == {
        'in': '/camera/color/image_raw', 'out/compressed': '/camera/color/image_raw/compressed'}
    codecs = [n for n in nodes if n.get('name') == 'hobot_codec_bpu_nv12']
    assert len(codecs) == int(bpu and installed)
    if codecs:
        codec = codecs[0]['parameters'][0]
        assert (codec['in_format'], codec['sub_topic'], codec['out_format']) == ('jpeg', '/image_jpeg', 'nv12')


def test_no_stvl_or_mux_uses_local_fallback_without_depth_clearing(tmp_path, monkeypatch):
    from tempfile import NamedTemporaryFile
    from launch import LaunchContext
    from launch_ros.actions import Node

    launch = load_module(ROBOT / 'launch/robot_stack.launch.py')
    monkeypatch.setattr(launch, '_has_pkg', lambda name: False)
    monkeypatch.setattr(launch, 'NamedTemporaryFile', lambda **kw: NamedTemporaryFile(dir=tmp_path, **kw))
    ctx = LaunchContext()
    ctx.launch_configurations.update(mode='localization', map_file='/tmp/demo', enable_hardware='false',
                                     enable_bpu='false', explore_autostart='false')
    with patch.object(launch, 'ExecuteProcess') as process:
        nodes = launch.stack(ctx)
    assert 'twist_mux' not in [node.node_executable for node in nodes if isinstance(node, Node)]
    assert process.call_args.kwargs['cmd'] == ['python3', str(ROBOT/'scripts/twist_mux_fallback.py')]
    sources = {}
    for path in tmp_path.glob('nav2_offline_*.yaml'):
        config = yaml.safe_load(path.read_text())
        for scope in ('local_costmap', 'global_costmap'):
            layer = params(config, scope).get('stvl_layer', {})
            if 'plugin' in layer:
                assert layer['plugin'] == 'nav2_costmap_2d::ObstacleLayer'
                assert layer['astra']['clearing'] is False
                sources[scope] = layer['astra']['topic']
    assert sources == {'local_costmap': '/fusion/obstacle_points', 'global_costmap': '/fusion/static_points'}


def test_localization_aligns_to_requested_final_heading():
    for loc in (config('nav2_localize'), yaml.safe_load((SIM/'nav2_localize_v2.yaml').read_text())):
        controller = params(loc, 'controller_server')
        assert controller['goal_checker']['yaw_goal_tolerance'] < .2
        assert controller['FollowPath'].get('rotate_to_goal_heading') is True


def test_mapping_keeps_fused_low_obstacles_in_local_costmap():
    for explore in (config('explore'), yaml.safe_load((SIM/'explore_v2.yaml').read_text())):
        local = params(explore, 'local_costmap')
        assert local['plugins'] == ['static_layer', 'obstacle_layer', 'stvl_layer', 'inflation_layer']
        assert local['static_layer']['map_topic'] == '/map'
        assert local['static_layer']['map_subscribe_transient_local']


def test_exploration_global_cost_field_and_approach_match():
    for explore in (config('explore'), yaml.safe_load((SIM/'explore_v2.yaml').read_text())):
        cost = params(explore, 'global_costmap')
        assert cost['inflation_layer']['inflation_radius'] == .36
        assert cost['footprint_padding'] == .015
        assert params(explore, 'controller_server')['FollowPath']['approach_velocity_scaling_dist'] == .60


@pytest.mark.parametrize('folder,tag', [(CFG, 'rdk'), (SIM, 'v2')])
@pytest.mark.parametrize('stage', ['explore', 'nav2_localize'])
def test_lane_history_cannot_outweigh_a_close_corner(folder, tag, stage):
    base = yaml.safe_load((folder/f'nav2_{tag}.yaml').read_text())
    config = yaml.safe_load((folder/f'{stage}_{tag}.yaml').read_text())
    grid, overlay = params(base, 'global_costmap'), params(config, 'global_costmap')
    local = {**params(base, 'local_costmap'), **params(config, 'local_costmap')}
    footprint = np.abs(yaml.safe_load(grid['footprint']))
    sweep = np.linalg.norm(footprint + local['footprint_padding'], axis=1).max()
    inscribed = footprint.min() + overlay['footprint_padding']
    layer = {**grid['inflation_layer'], **overlay['inflation_layer']}
    assert inscribed < sweep < layer['inflation_radius']
    # A bend already in the local inflation field must also cost the global route.
    assert layer['inflation_radius'] >= local['inflation_layer']['inflation_radius']
    # Humble InflationLayer and non-trinary StaticLayer, both in costmap units.
    cost = int(252*np.exp(-layer['cost_scaling_factor']*(sweep-inscribed)))
    assert int(.80*254) < cost < int(.98*254)  # remembered lane < corner < moving segment


@pytest.mark.parametrize('folder,tag', [(CFG, 'rdk'), (SIM, 'v2')])
@pytest.mark.parametrize('stage', ['explore', 'nav2_localize'])
def test_align_before_tracking_a_tight_bend(folder, tag, stage):
    base = yaml.safe_load((folder/f'nav2_{tag}.yaml').read_text())
    config = yaml.safe_load((folder/f'{stage}_{tag}.yaml').read_text())
    follow = {**params(base, 'controller_server')['FollowPath'],
              **params(config, 'controller_server')['FollowPath']}
    # Humble RotationShim defaults: 45 degrees at 0.5 m. At a recorded
    # 0.272 rad bend RPP repeatedly predicted an overlap after just 15 cm.
    enter = follow.get('angular_dist_threshold', .785)
    leave = follow.get('angular_disengage_threshold', .785)
    assert 0 < leave <= enter < .272
    assert follow.get('forward_sampling_distance', .5)*np.sin(leave) <= 2*params(base, 'local_costmap')['resolution']
    assert follow['use_collision_detection']


def test_cold_reload_keeps_lane_history_soft_but_yields_to_live_crossings():
    for loc in (config('nav2_localize'), yaml.safe_load((SIM/'nav2_localize_v2.yaml').read_text())):
        global_map = params(loc, 'global_costmap')
        assert global_map['static_layer']['map_topic'] == '/explore/navigation_map'
        assert not global_map['trinary_costmap'] and global_map['lethal_cost_threshold'] == 100
        local = params(loc, 'local_costmap')
        assert local['static_layer']['map_topic'] == '/map'
        # At the failed crossing the local arc was clear while the current
        # sweep was already on it. History and detour bands must not stop it.
        assert 'crossings' in local['plugins']
        assert local['crossings']['plugin'] == 'nav2_costmap_2d::StaticLayer'
        assert local['crossings']['map_topic'] == global_map['static_layer']['map_topic']
        assert local['crossings']['map_subscribe_transient_local']
        assert local['use_maximum'] and local['trinary_costmap']
        assert local['lethal_cost_threshold'] == 99


@pytest.mark.parametrize('path', [CFG/'nav2_rdk.yaml', SIM/'nav2_v2.yaml'])
@pytest.mark.parametrize('name', ['local_costmap', 'global_costmap'])
def test_lidar_returns_survive_the_source_height_filter(path, name):
    # Humble 1.1.20 filters transformed z per observation source before the layer.
    layer = params(yaml.safe_load(path.read_text()), name)['obstacle_layer']
    scan = layer['scan']
    assert 'scan' in layer['observation_sources'].split() and scan['topic'] == '/scan'
    assert scan['marking'] and scan['clearing']
    assert scan.get('min_obstacle_height', 0.) <= .161 < scan.get('max_obstacle_height', 0.)


@pytest.mark.parametrize('source, sim_time', [('fortress', True), ('astra', False), ('astra', True)])
def test_visual_slam_is_independent_of_motion_and_navigation_tf(source, sim_time):
    from launch import LaunchContext
    module = load_module(ROBOT / 'launch/visual_slam.launch.py')
    context = LaunchContext()
    context.launch_configurations.update(camera=source, use_sim_time=str(sim_time).lower(),
                                         database_path='/tmp/vision.db')
    with patch.object(module, 'Node') as create:
        module.stack(context)
    nodes = {call.kwargs['name']: call.kwargs for call in create.call_args_list}
    assert ('register' in nodes) == (source == 'astra')
    for name, node in nodes.items():
        if name.startswith('rectify_'):
            # image_transport also publishes image_rect/compressed and siblings.
            channel = name.removeprefix('rectify_')
            assert node['namespace'] == 'vision/' + channel
            assert dict(node['remappings'])['image'] == f'/camera/{channel}/image_raw'
        else:
            assert node['namespace'] == 'vision'
        params = node['parameters'][0]
        assert params['use_sim_time'] is sim_time
        if name in ('rgbd_odometry', 'rtabmap'):
            assert params['publish_tf'] is False
    rgbd = dict(nodes['rgbd_odometry']['remappings'])
    assert rgbd['depth/image'] == ('/camera/depth/image_raw' if source == 'fortress'
                                   else '/vision/depth_registered/image_rect')
    assert rgbd['rgb/camera_info'] == '/camera/color/camera_info'
    assert rgbd['odom'] == '/vision/vo'
    assert 'ekf_node' not in {node['executable'] for node in nodes.values()}
    slam = nodes['rtabmap']
    assert dict(slam['remappings'])['scan'] == '/scan_static'
    assert slam['parameters'][0]['odom_frame_id'] == 'odom_combined'
    assert slam['parameters'][0]['Grid/Sensor'] == '2'
    assert slam['parameters'][0]['map_frame_id'] == 'vision_map'
    assert slam['parameters'][0]['database_path'] == '/tmp/vision.db'


@pytest.mark.parametrize('enabled', [False, True])
def test_visual_velocity_opt_in_on_the_existing_filter(enabled):
    from launch import LaunchContext
    from launch_ros.actions import Node

    for path, cfg in [(ROBOT/'launch/robot_stack.launch.py', CFG/'ekf_rdk.yaml'),
                      (SIM.parent/'launch/sim_world.launch.py', SIM/'ekf_sim.yaml')]:
        module = load_module(path)
        ctx = LaunchContext()
        ctx.launch_configurations.update(visual_slam=str(enabled).lower(), mode='mapping',
            enable_hardware='true', enable_bpu='false', explore_autostart='false', map_file='',
            tier='tier1_thin_legs', gui='false', seed='0', camera_pitch_deg='0',
            camera_pitch_error_deg='0', skid_noise='1', scan_sigma='.01', dropout='auto')
        with (patch.object(module, 'Node', wraps=Node) as create,
              patch.object(module, 'get_package_share_directory', return_value='/tmp', create=True)):
            if path.name == 'robot_stack.launch.py':
                module.stack(ctx)
            else:
                from launch.events import Shutdown
                module.start(ctx)[0].event_handler.handle(Shutdown(), ctx)
        ekf, = [c.kwargs['parameters'] for c in create.call_args_list
                if c.kwargs.get('executable') == 'ekf_node']
        assert ekf[0] == str(cfg)
        base = params(yaml.safe_load(cfg.read_text()), 'ekf_filter_node')
        assert 'odom1' not in base
        assert base['imu0'] == ('/imu/stationary_corrected' if cfg.parent == CFG else '/imu/data_raw')
        if enabled:
            assert ekf[1] == {'odom1': '/vision/vo'}
            assert np.flatnonzero(base['odom1_config']).tolist() == [6, 7]
            assert base['odom1_twist_rejection_threshold'] == 3.0
        else:
            assert len(ekf) == 1
