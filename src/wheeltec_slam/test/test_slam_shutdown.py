"""Exercise source time, keyframes, redraw and shutdown on the real ROS mapper."""
import math
import os
import signal
import subprocess
import sys
import time

from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid
import rclpy
from sensor_msgs.msg import LaserScan
from slam_toolbox.srv import DeserializePoseGraph, Pause
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage
from tf2_ros import TransformBroadcaster


def ns_of(msg):
    return msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec


def check_source_time(node, ns, tf, odom, pub, scan, grids):
    stamps, poses = [], []

    def watch(msg):
        stamps.extend(ns_of(t) for t in msg.transforms if t.header.frame_id == ns + '_map')

    node.create_subscription(TFMessage, '/tf', watch, 50)
    node.create_subscription(PoseWithCovarianceStamped, 'pose', lambda p: poses.append(ns_of(p)), 10)
    reset = node.create_client(Trigger, 'slam_toolbox/reset')
    pause = node.create_client(Pause, 'slam_toolbox/pause_new_measurements')
    load = node.create_client(DeserializePoseGraph, 'slam_toolbox/deserialize_map')

    def call(client, request):
        assert client.wait_for_service(timeout_sec=5)
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=2.)
        assert future.done()
        return future.result()

    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.005)

    def send(yaw=0.):
        odom.header.stamp = scan.header.stamp = node.get_clock().now().to_msg()
        odom.transform.rotation.z = math.sin(yaw / 2)
        odom.transform.rotation.w = math.cos(yaw / 2)
        # Scan first: the message filter may wake on the TF listener.
        pub.publish(scan)
        tf.sendTransform(odom)
        return ns_of(scan)

    end = time.monotonic() + 5
    while (not node.count_publishers('pose') or not stamps) and time.monotonic() < end:
        spin(.04)
    send()
    spin(.1)
    assert stamps and not poses and not grids  # standby only
    assert call(reset, Trigger.Request()).success
    spin(.1)
    stamps.clear()
    spin(.12)
    assert not stamps  # waiting for a real measurement, no standby heartbeat
    for _ in range(7):
        last = send()
        spin(.04)
    spin(.15)
    assert len(poses) == 1 and len(grids) >= 2
    assert stamps[-1] == last + 250_000_000
    # No new rays entered the map. Still tick fusion, without relabeling the grid.
    assert grids[-1][0] == grids[-2][0] == poses[0], (grids[-2:], poses)
    stale = scan.header.stamp
    turn = send(.18)
    spin(.2)
    assert poses[-1] == turn and grids[-1][0] == turn
    scan.header.stamp = stale
    pub.publish(scan)
    spin(.15)
    assert len(poses) == 2 and stamps[-1] == turn + 250_000_000
    assert stamps == sorted(stamps)
    assert call(pause, Pause.Request()).status
    send(.4)
    spin(.15)
    assert len(poses) == 2 and stamps[-1] == turn + 250_000_000
    assert call(pause, Pause.Request()).status
    # An empty file request is acknowledged by Humble without loading a graph.
    call(load, DeserializePoseGraph.Request(match_type=DeserializePoseGraph.Request.START_AT_FIRST_NODE))
    resumed = send(.18)
    spin(.15)
    assert len(poses) == 2 and stamps[-1] == resumed + 250_000_000
    assert call(reset, Trigger.Request()).success
    pub.publish(scan)
    spin(.1)
    assert grids[-1][1] == 1 and len(poses) == 2
    fresh = send(.18)
    spin(.2)
    assert poses[-1] == fresh and grids[-1][0] == fresh and grids[-1][1] > 1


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
    node.create_subscription(OccupancyGrid, 'map', lambda m: maps.append((ns_of(m), len(m.data))), 1)
    # Accelerate rebuilds so shutdown overlaps mapping without a full simulator.
    params = [f'base_frame:={odom.child_frame_id}', f'odom_frame:={odom.header.frame_id}',
              f'map_frame:={ns}_map', f'scan_topic:=/{ns}/scan', f'map_name:=/{ns}/map',
              'min_laser_range:=0.16', 'max_laser_range:=12.0', 'use_map_saver:=false',
              'minimum_travel_distance:=0.0', 'minimum_time_interval:=0.0',
              'minimum_travel_heading:=0.10', 'scan_queue_size:=3', 'transform_timeout:=0.25',
              'start_paused:=true',
              'resolution:=0.03', 'map_update_interval:=0.03', 'use_scan_matching:=false']
    proc = subprocess.Popen([executable, '--ros-args', '-r', f'__ns:=/{ns}',
                             *[arg for p in params for arg in ('-p', p)]])
    try:
        check_source_time(node, ns, tf, odom, pub, scan, maps)
        maps.clear()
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
    assert code == 0 and i >= 120 and len(maps) >= 3 and min(n for _, n in maps) > 1, (code, i, len(maps))


if __name__ == '__main__':
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    rclpy.init(args=[])
    try:
        check(sys.argv[1])
    finally:
        rclpy.try_shutdown()
