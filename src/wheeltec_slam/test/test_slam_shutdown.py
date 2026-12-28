"""Stop the actual asynchronous mapper while a subscriber requests fresh grids."""
import math
import os
import signal
import subprocess
import sys
import time

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
import rclpy
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformBroadcaster


def check(executable):
    ns = f'slam_test_{os.getpid()}'
    node = rclpy.create_node('scan_source', namespace=ns)
    tf = TransformBroadcaster(node)
    odom = TransformStamped(child_frame_id=ns+'_laser')
    odom.header.frame_id = ns+'_odom'
    pub = node.create_publisher(LaserScan, 'scan', 1)
    scan = LaserScan(range_min=.16, range_max=12., angle_min=-math.pi,
                     angle_max=math.pi-2*math.pi/540, angle_increment=2*math.pi/540,
                     ranges=[9.]*540)
    scan.header.frame_id = odom.child_frame_id
    maps = []
    node.create_subscription(OccupancyGrid, 'map', lambda msg: maps.append(len(msg.data)), 1)
    # Accelerate rebuilds so shutdown overlaps mapping without a full simulator.
    params = [f'base_frame:={odom.child_frame_id}', f'odom_frame:={odom.header.frame_id}',
              f'map_frame:={ns}_map', f'scan_topic:=/{ns}/scan', f'map_name:=/{ns}/map',
              'min_laser_range:=0.16', 'max_laser_range:=12.0', 'use_map_saver:=false',
              'minimum_travel_distance:=0.0', 'minimum_time_interval:=0.0',
              'minimum_travel_heading:=0.10', 'scan_queue_size:=3',
              'resolution:=0.03', 'map_update_interval:=0.03', 'use_scan_matching:=false']
    proc = subprocess.Popen([executable, '--ros-args', '-r', f'__ns:=/{ns}',
                             *[arg for p in params for arg in ('-p', p)]])
    try:
        end = time.monotonic() + 10
        i = 0
        while (i < 120 or len(maps) < 3) and time.monotonic() < end and proc.poll() is None:
            if i or pub.get_subscription_count():
                odom.header.stamp = scan.header.stamp = node.get_clock().now().to_msg()
                odom.transform.rotation.z = math.sin(i*.08)
                odom.transform.rotation.w = math.cos(i*.08)
                tf.sendTransform(odom)
                pub.publish(scan)
                i += 1
            rclpy.spin_once(node, timeout_sec=.01)
    finally:
        proc.send_signal(signal.SIGINT)
        try:
            code = proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()
            raise
        node.destroy_node()
    assert code == 0 and i >= 120 and len(maps) >= 3 and min(maps) > 1, (code, i, len(maps))


if __name__ == '__main__':
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    rclpy.init(args=[])
    try:
        check(sys.argv[1])
    finally:
        rclpy.try_shutdown()
