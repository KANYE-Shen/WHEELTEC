"""Exercise the real Humble signal handlers without starting any motion clients."""
import os
from pathlib import Path
import signal
import subprocess
import sys

import pytest
from rclpy.node import Node
from sensor_msgs.msg import LaserScan


@pytest.mark.parametrize('entry', ['explorer', 'adapter'])
@pytest.mark.parametrize('sig', ['SIGINT', 'SIGTERM'])
def test_shutdown_during_take_message(entry, sig):
    # Keep the process-wide handlers out of pytest.
    subprocess.run([sys.executable, __file__, sig, entry], check=True, timeout=20,
                   env=dict(os.environ, ROS_LOCALHOST_ONLY='1'))


if __name__ == '__main__':
    # Signal inside the native subscription's conversion, not between spin calls.
    init = LaserScan.__init__

    def interrupt(self, **kwargs):
        init(self, **kwargs)
        LaserScan.__init__ = init
        signal.raise_signal(getattr(signal, sys.argv[1]))

    def probe():
        node = Node(f'shutdown_probe_{os.getpid()}')
        scan = LaserScan()
        pub = node.create_publisher(LaserScan, '~/scan', 1)
        # Like both real nodes, publish from the interrupted callback.
        output = node.create_publisher(LaserScan, '~/output', 1)
        node.create_subscription(LaserScan, '~/scan', output.publish, 1)
        node.create_timer(.05, lambda: pub.publish(scan))
        LaserScan.__init__ = interrupt
        return node

    if sys.argv[2] == 'adapter':
        sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
        from sim.scripts import sim_sensor_adapter as entry
        entry.Adapter = probe
    else:
        from wheeltec_explore import explorer_node as entry
        entry.Explorer = probe
    entry.main()
    assert LaserScan.__init__ is init
