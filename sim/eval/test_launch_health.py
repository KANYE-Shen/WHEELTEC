"""A ros2 launch wrapper can exit 0 after killing a nested component."""
import pytest
from unittest.mock import Mock, patch

from sim.eval.launch_health import LaunchHealth


@pytest.mark.parametrize('failure', [
    "[INFO] [ign-4]: sending signal 'SIGKILL' to process[ign-4]",
    '[ERROR] [nav-9]: process has died [pid 123, exit code -11]',
    'exit code -9',
    'CRITICAL FAILURE: SERVER collision_monitor IS DOWN after not receiving a heartbeat',
])
def test_late_child_failure_overrules_clean_parent_exit(tmp_path, failure):
    log = tmp_path/'launch.log'
    log.write_text('[INFO] [nav-9]: process started\n')
    health = LaunchHealth(log)
    health.check()
    with log.open('a') as out:
        print(failure, file=out)
    proc = Mock(pid=123, returncode=0)
    proc.poll.return_value = 0
    with patch('os.killpg', side_effect=ProcessLookupError), pytest.raises(RuntimeError, match='launch.log'):
        health.stop(proc)


def test_clean_group_allows_normal_shutdown_but_checks_return_code(tmp_path):
    log = tmp_path/'launch.log'
    log.write_text("[INFO] sending signal 'SIGINT'\n[INFO] process has finished cleanly\n")
    proc = Mock(pid=321, returncode=0)
    proc.poll.return_value = 0
    with patch('os.killpg', side_effect=ProcessLookupError):
        LaunchHealth(log).stop(proc)
        proc.returncode = 1
        with pytest.raises(RuntimeError, match='exited 1'):
            LaunchHealth(log).stop(proc)
        LaunchHealth(log).stop(proc, lifecycle_ok=True)


def test_lost_heartbeat_aborts_a_running_trial(tmp_path):
    log = tmp_path/'launch.log'
    log.write_text('CRITICAL FAILURE: SERVER collision_monitor IS DOWN\n')
    with pytest.raises(RuntimeError, match='collision_monitor'):
        LaunchHealth(log).check()
