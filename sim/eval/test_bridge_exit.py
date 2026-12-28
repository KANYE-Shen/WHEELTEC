"""Humble launch shutdown ordering, with no Gazebo or bridge installation."""
import asyncio
from pathlib import Path
import runpy
import signal
from unittest.mock import AsyncMock, Mock, patch

from launch import LaunchContext
from launch.actions import EmitEvent, TimerAction
from launch.events import Shutdown
from launch.events.process import SignalProcess
from launch_ros.actions import Node
import pytest

WORLD = Path(__file__).resolve().parents[1]/'launch/sim_world.launch.py'


def world_context(tmp_path, monkeypatch, noninteractive=False):
    monkeypatch.setattr('tempfile.tempdir', str(tmp_path))
    context = LaunchContext(noninteractive=noninteractive)
    context.launch_configurations.update(tier='tier1_thin_legs', gui='false', seed='0',
                                         camera_pitch_deg='0', camera_pitch_error_deg='0',
                                         skid_noise='1', scan_sigma='.01', dropout='auto')
    return context


def test_only_world_bridge_depends_on_server(tmp_path, monkeypatch):
    context = world_context(tmp_path, monkeypatch)
    _, bridge, ekf, adapter, server = runpy.run_path(str(WORLD))['start'](context)
    assert bridge.node_executable == 'parameter_bridge'
    assert bridge.source is server and type(ekf) is Node


@pytest.mark.parametrize('noninteractive, custom', [(True, False), (False, False), (True, True)])
def test_launch_owns_noninteractive_sigint(tmp_path, monkeypatch, noninteractive, custom):
    context = world_context(tmp_path, monkeypatch, noninteractive)
    original = Mock() if custom else signal.default_int_handler
    previous = signal.signal(signal.SIGINT, original)
    try:
        cleanup = runpy.run_path(str(WORLD))['start'](context)[0]
        handler = signal.getsignal(signal.SIGINT)
        if noninteractive and not custom:
            assert callable(handler) and handler is not original
            handler(signal.SIGINT, None)  # Do not interrupt the asyncio callback.
        else:
            assert handler is original
        cleanup.event_handler.handle(Shutdown(), context)
        assert signal.getsignal(signal.SIGINT) is original
    finally:
        signal.signal(signal.SIGINT, previous)


@pytest.mark.parametrize('case', ['normal', 'source_exited', 'source_stuck', 'bridge_exited'])
def test_only_first_interrupt_waits(case):
    async def check():
        loop = asyncio.get_running_loop()
        source, bridge = loop.create_future(), loop.create_future()
        if case == 'source_exited':
            source.set_result(None)
        if case == 'bridge_exited':
            bridge.set_result(None)
        node = runpy.run_path(str(WORLD))['DrainBridge'](
            Mock(get_asyncio_future=lambda: source), executable='parameter_bridge')
        context = Mock(asyncio_loop=loop, emit_event=AsyncMock())
        event = SignalProcess(signal_number=signal.SIGINT, process_matcher=lambda p: p is node)
        timers = [TimerAction(period=t, actions=[]) for t in (5., 10.)]
        with patch.object(Node, '_shutdown_process', return_value=[*timers, EmitEvent(event=event)]):
            actions = node._shutdown_process(context, send_sigint=True)
        assert actions[:2] == timers
        with patch.object(node, 'get_asyncio_future', return_value=bridge):
            actions[-1].execute(context)
            await asyncio.sleep(0)
            context.emit_event.assert_not_awaited()
            if case in ('normal', 'bridge_exited'):
                source.set_result(None)
            await asyncio.wait_for(actions[-1].get_asyncio_future(), timeout=3.)
        assert not source.cancelled()
        if case == 'bridge_exited':
            context.emit_event.assert_not_awaited()
        else:
            context.emit_event.assert_awaited_once_with(event)

    asyncio.run(check())
