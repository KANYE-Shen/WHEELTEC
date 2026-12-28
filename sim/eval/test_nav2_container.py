"""Check teardown dependencies without starting any nodes."""
from pathlib import Path
import runpy

from launch import LaunchContext
from launch.utilities import perform_substitutions
from launch_ros.actions import ComposableNodeContainer
import pytest
import yaml

SIM = Path(__file__).resolve().parents[1]


@pytest.mark.parametrize('mode', ['mapping', 'localization'])
def test_behavior_plugins_stay_loaded_only_in_nav2(mode):
    context = LaunchContext()
    context.launch_configurations.update(mode=mode, map_file='/tmp/example', explore='true',
                                         explore_autostart='false')
    stack = runpy.run_path(str(SIM/'launch/sim_stack.launch.py'))['stack']
    env = {n.node_executable: {perform_substitutions(context, k): perform_substitutions(context, v)
                               for k, v in n.additional_env or []}
           for n in stack(context) if isinstance(n, ComposableNodeContainer)}
    assert 'LD_PRELOAD' not in env['component_container_mt']
    nav = env['component_container_isolated']
    params = yaml.safe_load((SIM/'config/nav2_v2.yaml').read_text())['behavior_server']['ros__parameters']
    libraries = {'nav2_behaviors/Spin': 'libnav2_spin_behavior.so',
                 'nav2_behaviors/BackUp': 'libnav2_back_up_behavior.so',
                 'nav2_behaviors/Wait': 'libnav2_wait_behavior.so'}
    assert {libraries[params[name]['plugin']] for name in params['behavior_plugins']} <= set(
        nav.get('LD_PRELOAD', '').split())
