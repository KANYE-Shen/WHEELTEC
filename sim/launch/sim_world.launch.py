"""ros2 launch sim/launch/sim_world.launch.py tier:=tier4_extreme_lab camera_pitch_deg:=1.5"""
import asyncio
from math import radians
from pathlib import Path
import signal
from tempfile import NamedTemporaryFile
from xml.etree import ElementTree as ET

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueCoroutine,
                            OpaqueFunction, RegisterEventHandler, Shutdown)
from launch.event_handlers import OnShutdown
from launch.events.process import SignalProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SIM = Path(__file__).resolve().parents[1]


class DrainBridge(Node):
    """Humble ros_gz#1056: SIGINT can race an in-flight Gazebo callback.

    Only launch-managed interrupts can be ordered, not a direct group signal.
    Keep launch's SIGTERM/SIGKILL deadlines even if Gazebo never stops.
    """

    def __init__(self, source, **kwargs):
        super().__init__(**kwargs)
        self.source = source

    async def interrupt(self, context, event):
        source = self.source.get_asyncio_future()
        if source is not None:
            await asyncio.wait([source], timeout=2.)
        await asyncio.sleep(.1)  # Allow queued callbacks to drain.
        if not self.get_asyncio_future().done():
            await context.emit_event(event)

    def _shutdown_process(self, context, *, send_sigint):
        actions = super()._shutdown_process(context, send_sigint=send_sigint)
        for i, action in enumerate(actions or []):
            if (isinstance(action, EmitEvent) and isinstance(action.event, SignalProcess)
                    and action.event.signal == signal.SIGINT):
                actions[i] = OpaqueCoroutine(coroutine=self.interrupt, args=[action.event])
        return actions


def _defer_sigint(signum, frame):
    # Humble's AsyncSafeSignalManager dispatches SIGINT via set_wakeup_fd.
    # Raising KeyboardInterrupt here can lose asyncio.wait's completion callback
    # (python/cpython#83803). SIG_IGN would also disable the wakeup.
    pass


def start(context):
    def arg(key):
        return LaunchConfiguration(key).perform(context)

    tier = arg('tier')
    pitch = float(arg('camera_pitch_deg'))
    error = float(arg('camera_pitch_error_deg'))
    # Only the physical bracket moves. The estimator still sees nominal TF.
    world = ET.parse(SIM / 'worlds' / f'{tier}.sdf')
    lab = world.find('world')
    include = lab.find('include')
    robot = ET.parse(SIM / 'models/mini_4wd_sim/model.sdf').find('model')
    robot.insert(0, include.find('pose'))
    pose = robot.find(".//sensor[@name='astra_pro']/pose")
    values = pose.text.split()
    values[4] = str(radians(pitch + error))
    pose.text = ' '.join(values)
    lab.remove(include)
    lab.append(robot)
    if lab.find('scene') is None:
        scene = ET.SubElement(lab, 'scene')
        ET.SubElement(scene, 'shadows').text = 'false'
    with NamedTemporaryFile(suffix='.sdf', delete=False) as tmp:
        world.write(tmp)
    srv_cmd = ['ign', 'gazebo', '-r', '-s', '-v', '2', '--render-engine', 'ogre']
    use_gui = arg('gui').lower() == 'true'
    dropout = arg('dropout')
    if dropout == 'auto':
        dropout = .03 if tier == 'tier4_extreme_lab' else 0.
    params = ['use_sim_time:=true', 'metadata:='+str(SIM / 'worlds' / f'{tier}.meta.json'),
              'seed:='+arg('seed'), f'camera_pitch_deg:={pitch}',
              f'camera_pitch_error_deg:={error}', 'skid_noise:='+str(float(arg('skid_noise'))),
              'scan_sigma:='+str(float(arg('scan_sigma'))),
              'dropout:='+str(float(dropout))]
    # Server sensors use software Ogre1 (D3D12 saturates Ogre1 sensor rays);
    # GUI client (-g) runs in its own process on native Windows D3D12 hardware GPU!
    render_env = {
        'LIBGL_ALWAYS_SOFTWARE': '1',
        'GALLIUM_DRIVER': 'softpipe' if pitch + error else 'llvmpipe',
        'LP_NUM_THREADS': '16',
    }

    def stop_world(event, context):
        if not context.is_shutdown:
            return [Shutdown(reason=f'{event.process_name} exited')]

    def cleanup(event, context):
        if signal.getsignal(signal.SIGINT) is _defer_sigint:
            signal.signal(signal.SIGINT, signal.default_int_handler)
        Path(tmp.name).unlink(missing_ok=True)

    visual = LaunchConfiguration('visual_slam', default='false').perform(context) == 'true'
    server = ExecuteProcess(cmd=srv_cmd + [tmp.name], additional_env=render_env, on_exit=stop_world)
    actions = [
        RegisterEventHandler(OnShutdown(on_shutdown=cleanup)),
        DrainBridge(server, package='ros_gz_bridge', executable='parameter_bridge',
                    parameters=[{'config_file': str(SIM / 'config/bridge.yaml')}]),
        Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
             parameters=[str(SIM / 'config/ekf_sim.yaml')] + ([{'odom1': '/vision/vo'}] if visual else []),
             remappings=[('odometry/filtered', '/odom_combined')]),
        ExecuteProcess(cmd=['python3', str(SIM / 'scripts/sim_sensor_adapter.py'), '--ros-args',
                            *[v for p in params for v in ('-p', p)]], on_exit=stop_world),
        server,
    ]
    if use_gui:
        actions.append(ExecuteProcess(
            cmd=['ign', 'gazebo', '-g', '-v', '2', '--render-engine', 'ogre'],
            additional_env={'MESA_D3D12_DEFAULT_ADAPTER_NAME': 'NVIDIA'}))
    if context.noninteractive and signal.getsignal(signal.SIGINT) is signal.default_int_handler:
        signal.signal(signal.SIGINT, _defer_sigint)
    return actions


def generate_launch_description():
    tiers = sorted(p.stem for p in (SIM / 'worlds').glob('tier*.sdf'))
    return LaunchDescription([
        DeclareLaunchArgument('tier', default_value=tiers[0], choices=tiers),
        DeclareLaunchArgument('gui', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('seed', default_value='0'),
        DeclareLaunchArgument('camera_pitch_deg', default_value='0.0'),
        DeclareLaunchArgument('camera_pitch_error_deg', default_value='0.0'),
        DeclareLaunchArgument('skid_noise', default_value='1.0'),
        DeclareLaunchArgument('scan_sigma', default_value='0.01'),
        DeclareLaunchArgument('dropout', default_value='auto', description='LiDAR dropout probability, auto selects 3% in tier 4 and zero elsewhere'),
        OpaqueFunction(function=start),
    ])
