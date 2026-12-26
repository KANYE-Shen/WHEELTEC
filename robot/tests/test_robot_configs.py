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
    assert (ekf['odom0'], ekf['imu0']) == ('/odom', '/imu/data_raw')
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
    for folder in (ROBOT, SIM.parent):
        tree = ET.parse(folder/'config/nav2_bt_stage2.xml')
        assert float(tree.find('.//RateController').get('hz')) == 2.
        assert tree.find('.//Wait') is not None
        assert tree.find('.//Spin') is None and tree.find('.//BackUp') is None
        assert '--require-posegraph' in (folder/f'run_{folder.name}_ui.sh').read_text()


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
    mapping = mode == 'mapping'
    assert ('explorer_node' in executables) == mapping
    assert ('motion_gated_slam' in executables) == mapping
    assert ('wheeltec_fusion::PoseGraphMapFuserNode' in plugins) == mapping
    assert ('localization_slam_toolbox_node' in executables) != mapping
    assert ('nav2_map_server::MapServer' in plugins) != mapping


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
