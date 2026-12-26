"""Exercise startup contracts without a robot, driver node or network connection."""
from pathlib import Path
import os
import subprocess
from unittest.mock import Mock, patch

import pytest

ROOT = Path(__file__).resolve().parents[2]
ROBOT = ROOT / 'robot'


def test_launchers_do_not_clean_shared_state():
    for path in [ROBOT/'deploy_rdk.sh', ROBOT/'run_robot_ui.sh', ROBOT/'scripts/stack_runner.sh']:
        text = path.read_text()
        for shared in ('pkill ', 'killall ', '/dev/shm/', '$HOME/.ros/log', '/etc/sudoers.d/'):
            assert shared not in text, (path.name, shared)


def test_runner_modes_in_git():
    # DrvFS often reports +x even when a fresh Linux clone cannot exec the file.
    if (ROOT/'.git').exists():
        paths = ['robot/scripts/stack_runner.sh', 'sim/scripts/sim_stack_runner.sh']
        index = subprocess.check_output(['git', 'ls-files', '-s', '--', *paths], cwd=ROOT, text=True)
        assert len(index.splitlines()) == 2
        assert all(line.startswith('100755 ') for line in index.splitlines()), index


@pytest.mark.parametrize('override, expected', [(None, '1'), ('0', '0')])
def test_robot_environment_after_all_overlays(tmp_path, override, expected):
    # Emulate vendor setup.bash overwriting ROS_LOCALHOST_ONLY at the very last source.
    workspace = tmp_path/'test ws'
    (workspace/'install').mkdir(parents=True)
    (workspace/'install/setup.bash').write_text('export ROS_LOCALHOST_ONLY=0\n')
    env = dict(HOME=str(tmp_path), PATH=os.defpath, ROS_LOCALHOST_ONLY='0', ROBOT_WS=str(workspace))
    if override is not None:
        env['WHEELTEC_LOCALHOST_ONLY'] = override
    cmd = 'set -e; source "$1"; printf "%s" "$ROS_LOCALHOST_ONLY"'
    result = subprocess.check_output(['bash', '-c', cmd, 'test', str(ROBOT/'scripts/ros_env.sh')],
                                     cwd=ROOT, env=env, text=True)
    assert result == expected


def test_role_locks_exclude_duplicates_but_allow_stack_child(tmp_path):
    env = dict(HOME=str(tmp_path), PATH=os.defpath, ROBOT_WS=str(tmp_path / 'ws'))
    command = ['bash', '-ec', 'source "$1"; claim_runtime "$2"', 'test',
               str(ROBOT/'scripts/ros_env.sh')]
    (tmp_path/'ws').mkdir()
    with (tmp_path/'ws/web.lock').open('w') as handle:
        subprocess.run(['flock', '-n', str(handle.fileno())], pass_fds=[handle.fileno()], check=True)
        busy = subprocess.run(command + ['web'], env=env, capture_output=True, text=True)
        assert busy.returncode != 0 and 'already running' in busy.stderr
        subprocess.run(command + ['stack'], env=env, check=True)
    subprocess.run(command + ['web'], env=env, check=True)


@pytest.mark.parametrize('commands_during_stop', [False, True])
def test_offline_mux_never_replays_a_command_across_stop(commands_during_stop):
    from geometry_msgs.msg import Twist
    from std_msgs.msg import Bool
    from robot.scripts.twist_mux_fallback import TwistMuxFallback

    mux = TwistMuxFallback.__new__(TwistMuxFallback)
    mux.pub = Mock()
    mux.timeout, mux.estop, mux.last_zero_sent = .5, False, True
    mux.teleop = mux.nav = (0., Twist())
    nav, manual = Twist(), Twist()
    nav.linear.x, manual.angular.z = .1, .25
    with patch('time.monotonic', return_value=10.) as now:
        mux.on_nav(nav)
        mux.tick()
        mux.on_teleop(manual)
        mux.on_estop(Bool(data=True))
        if commands_during_stop:
            mux.on_nav(nav)
            mux.on_teleop(manual)
            mux.tick()
        now.return_value = 10.1
        mux.on_estop(Bool(data=False))
        mux.tick()
        assert [c.args[0] for c in mux.pub.publish.call_args_list] == [nav, manual, Twist()]
        mux.on_nav(nav)
        mux.tick()
        mux.pub.publish.assert_called_with(nav)
        now.return_value = 10.61
        mux.tick()
        mux.pub.publish.assert_called_with(Twist())


@pytest.mark.parametrize('legacy', ['ours', 'other', 'unreadable', 'empty'])
def test_user_service_migrates_only_this_checkouts_generated_job(tmp_path, legacy):
    # Fake both managers: neither the host's services nor its crontab are touched.
    home = tmp_path/'home'
    repo = home/'source tree'
    repo.mkdir(parents=True)
    systemctl = tmp_path/'systemctl'
    systemctl.write_text('#!/bin/sh\necho "$@" >> "$HOME/commands"\n')
    crontab = tmp_path/'crontab'
    crontab.write_text("""#!/bin/sh
if [ "$1" = -l ]; then
    if [ "$MODE" = unreadable ]; then echo denied >&2; exit 1; fi
    cat "$HOME/table"
else
    cat > "$HOME/new"
fi
""")
    crontab.chmod(0o755)
    systemctl.chmod(0o755)
    keep = ('MAILTO=""\n@reboot /opt/other/run_robot_ui.sh\n'
            f'@reboot /bin/bash \'{repo}/robot/run_robot_ui.sh\' --custom\n')
    job = ("@reboot sleep 8 && pgrep -f 'web/backend/bridge.py' >/dev/null || "
           f"/bin/bash '{repo}/robot/run_robot_ui.sh' > '{home}/maps/web_ui.log' 2>&1\n")
    table = '' if legacy == 'empty' else keep
    (home/'table').write_text(table + (job if legacy == 'ours' else ''))
    env = dict(HOME=str(home), PATH=f'{tmp_path}:{os.defpath}', MODE=legacy)
    subprocess.run(['bash', str(ROBOT/'scripts/install_user_service.sh'), str(repo)], env=env, check=True)
    if legacy == 'ours':
        assert (home/'new').read_text() == keep
    else:
        assert not (home/'new').exists()
    unit = (home/'.config/systemd/user/wheeltec-web.service').read_text()
    assert 'WantedBy=default.target' in unit and 'KillMode=control-group' in unit
    assert f'ExecStart=/bin/bash "{repo}/robot/run_robot_ui.sh"' in unit
    desktop = (home/'.config/autostart/wheeltec-web.desktop').read_text()
    assert 'Exec=/usr/bin/systemctl --user start wheeltec-web.service' in desktop
    assert (home/'commands').read_text().splitlines() == [
        '--user daemon-reload', '--user enable --now wheeltec-web.service']
