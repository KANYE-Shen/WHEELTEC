#!/usr/bin/env python3
"""Expose Fortress sensors as the mini_4wd ROS interfaces."""
from array import array
import json
from math import atan2, cos, hypot, pi, radians, sin
from pathlib import Path

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, Imu, LaserScan
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from tf2_ros import StaticTransformBroadcaster

DEPTH_FRAME = 'camera_depth_optical_frame'
COLOR_FRAME = 'camera_color_optical_frame'
CAMERA = (.10709, .00032, .07670)
BASE_Z = .0682
ANGLE = np.linspace(0, 2*pi, 64, endpoint=False)
RIM_X, RIM_Y = .24*np.cos(ANGLE), .24*np.sin(ANGLE)


def depth_mm(z, rng):
    valid = (z >= .60) & (z <= 4.50)
    clean = np.where(valid, z, np.float32(0))
    # OpenCV fills a float32 buffer in place. Each frame takes its seed from
    # the independent depth stream so scan dropouts cannot change depth noise.
    noise = np.empty_like(clean)
    cv2.setRNGSeed(int(rng.integers(1, 2**31)))
    cv2.randn(noise, 0, 2.5)
    noise *= clean
    noise += 1000
    noise *= clean  # millimetres, sigma = 2.5 z^2
    np.clip(noise, 600, 4500, out=noise)
    noise *= valid
    return np.rint(noise, out=noise).astype(np.uint16)


def project_person(x, y, camera_z, pitch, k, depth):
    """Project both cylinder rims, then require measured foreground on its silhouette."""
    if x <= 0 or not .6 <= hypot(x, y) <= 5:
        return None
    fx, fy, cx, cy = k
    cp, sp = cos(pitch), sin(pitch)
    down = np.array([[camera_z], [camera_z-1.70]])
    forward = x + RIM_X
    z = forward*cp + down*sp
    if z.min() <= 0:
        return None
    u = cx - fx*(y+RIM_Y)/z
    v = cy + fy*(down*cp - forward*sp)/z
    u1, u2 = max(0, round(u.min())), min(319, round(u.max()))
    v1, v2 = max(0, round(v.min())), min(239, round(v.max()))
    if u2 <= u1 or v2 <= v1:
        return None
    # Back-project a sparse ROI. Wall returns in front of or behind the body fail.
    rows, cols = np.ogrid[v1:v2+1:4, u1:u2+1:4]
    d = depth[v1:v2+1:4, u1:u2+1:4] * .001
    dx = d*(cp - sp*(rows-cy)/fy) - x
    dy = -d*(cols-cx)/fx - y
    r2 = dx*dx + dy*dy
    seen = (d > 0) & (r2 <= .32**2) & (r2 >= .09**2) & (dx*x + dy*y < 0)
    if np.count_nonzero(seen) < max(4, .04*d.size):
        return None
    return dict(u1=u1, v1=v1, u2=u2, v2=v2, score=.95, label='person',
                depth_m=round(float(np.median(d[seen])), 3))


def seconds(stamp):
    return stamp.sec + stamp.nanosec*1e-9


class Adapter(Node):
    def __init__(self):
        super().__init__('sim_sensor_adapter')
        def param(name, default):
            return self.declare_parameter(name, default).value

        seed = np.random.SeedSequence(param('seed', 0))
        self.lidar_rng, self.depth_rng, self.skid_rng = map(np.random.default_rng, seed.spawn(3))
        self.sigma = param('scan_sigma', .01)
        self.dropout = param('dropout', 0.)
        self.skid = param('skid_noise', 1.)
        self.pitch = radians(param('camera_pitch_deg', 0.))
        self.physical_pitch = self.pitch + radians(param('camera_pitch_error_deg', 0.))
        self.bias = 0.
        self.last_odom = None
        self.k = None
        self.poses = {}
        self.broadcast_frames()
        self.walkers = {}
        for actor in json.loads(Path(param('metadata', '')).read_text())['actors']:
            name = actor['name']
            pub = self.create_publisher(Twist, f'/sim/{name}/velocity', 1)
            self.walkers[name] = (actor, pub)
        if self.walkers:
            self.create_timer(.05, self.walk)
        self.create_subscription(TFMessage, '/simulation/dynamic_poses', self.pose, 1)
        for kind, topic, output, callback in [
            (LaserScan, 'scan_raw', '/scan', self.scan), (Odometry, 'odom_raw', '/odom', self.odom),
            (Imu, 'imu_raw', '/imu/data_raw', self.imu),
            (CameraInfo, 'camera/camera_info', '/camera/depth/camera_info', self.info),
            (Image, 'camera/image', '/camera/color/image_raw', self.color),
            (Image, 'camera/depth_image', '/camera/depth/image_raw', self.depth),
        ]:
            setattr(self, callback.__name__ + '_pub', self.create_publisher(kind, output, 5))
            self.create_subscription(kind, '/sim/'+topic, callback, qos_profile_sensor_data)
        self.color_info_pub = self.create_publisher(CameraInfo, '/camera/color/camera_info', 5)
        self.box_pub = self.create_publisher(String, '/perception/person_boxes', 5)

    def broadcast_frames(self):
        self.static_tf = StaticTransformBroadcaster(self)
        optical = (-.5, .5, -.5, .5)
        identity = (0., 0., 0., 1.)
        frames = []
        for parent, child, xyz, quat in [
            ('base_footprint', 'base_link', (0., 0., BASE_Z), identity),
            ('base_link', 'laser', (.03163, .00009, .09292), identity),
            ('base_link', 'camera_link', CAMERA, (0., sin(self.pitch/2), 0., cos(self.pitch/2))),
            ('base_link', 'gyro_link', (0., 0., 0.), identity),
            ('camera_link', DEPTH_FRAME, (0., 0., 0.), optical),
            ('camera_link', COLOR_FRAME, (0., 0., 0.), optical),
        ]:
            tf = TransformStamped()
            tf.header.frame_id, tf.child_frame_id = parent, child
            p, q = tf.transform.translation, tf.transform.rotation
            p.x, p.y, p.z = xyz
            q.x, q.y, q.z, q.w = quat
            frames.append(tf)
        self.static_tf.sendTransform(frames)

    def pose(self, msg):
        self.poses = {t.child_frame_id: t.transform for t in msg.transforms}

    def walk(self):
        # Cosine shuttles with zero endpoint speed. Track world paths using actual poses.
        t = self.get_clock().now().nanoseconds * 1e-9
        for name, (actor, pub) in self.walkers.items():
            if name not in self.poses:
                continue
            pos = self.poses[name].translation
            w = 2*pi/actor['period']
            cmd = Twist()
            for axis, start, end in zip(('x', 'y'), actor['start'], actor['end']):
                half = (end-start)/2
                error = start + half*(1-cos(w*t)) - getattr(pos, axis)
                speed = half*w*sin(w*t) + 3*error
                setattr(cmd.linear, axis, max(-1.4, min(1.4, speed)))
            pub.publish(cmd)

    def scan(self, msg):
        msg.header.frame_id = 'laser'
        ranges = np.frombuffer(msg.ranges, np.float32)
        angle = msg.angle_min + np.arange(ranges.size)*msg.angle_increment
        # Ogre1 softpipe occasionally emits isolated near-clip sentinel values.
        # Report these as missing beams before noise, preserving contiguous near hits.
        clipped = (ranges == msg.range_min) & (np.roll(ranges, 1) > msg.range_min+.025)
        ranges[clipped & (np.roll(ranges, -1) > msg.range_min+.025)] = np.inf
        ranges += self.lidar_rng.normal(0, self.sigma, ranges.size)
        if self.dropout:
            ranges[self.lidar_rng.random(ranges.size) < self.dropout] = np.inf
        ranges[(angle >= radians(150)) & (angle <= pi+1e-6)] = np.nan
        self.scan_pub.publish(msg)

    def info(self, msg):
        msg.header.frame_id = DEPTH_FRAME
        self.k = msg.k[0], msg.k[4], msg.k[2], msg.k[5]
        self.info_pub.publish(msg)
        # Same optical centre in Fortress. Apply the pixel-centre convention of resize().
        msg.header.frame_id = COLOR_FRAME
        msg.width, msg.height = 640, 480
        for matrix, stride in ((msg.k, 3), (msg.p, 4)):
            matrix[0] *= 2
            matrix[stride+1] *= 2
            matrix[2] = 2*matrix[2]+.5
            matrix[stride+2] = 2*matrix[stride+2]+.5
        self.color_info_pub.publish(msg)

    def color(self, msg):
        msg.header.frame_id = COLOR_FRAME
        rgb = np.frombuffer(msg.data, np.uint8).reshape(240, 320, 3)
        msg.data = array('B', cv2.resize(rgb, (640, 480)).tobytes())
        msg.width, msg.height, msg.step = 640, 480, 1920
        self.color_pub.publish(msg)

    def depth(self, msg):
        z = np.frombuffer(msg.data, np.float32).reshape(240, 320)
        depth = depth_mm(z, self.depth_rng)
        msg.header.frame_id = DEPTH_FRAME
        msg.encoding, msg.step, msg.data = '16UC1', 640, array('B', depth.tobytes())
        self.depth_pub.publish(msg)
        boxes = []
        base = self.poses.get('mini_4wd_sim')
        if base and self.k:
            p, q = base.translation, base.rotation
            yaw = atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
            for name, transform in self.poses.items():
                if not name.startswith('human_actor_'):
                    continue
                a = transform.translation
                dx, dy = a.x-p.x, a.y-p.y
                x = dx*cos(yaw) + dy*sin(yaw) - CAMERA[0]
                y = dy*cos(yaw) - dx*sin(yaw) - CAMERA[1]
                box = project_person(x, y, BASE_Z+CAMERA[2]+p.z-a.z, self.physical_pitch, self.k, depth)
                if box:
                    boxes.append(box)
        payload = dict(stamp=seconds(msg.header.stamp), frame_id=DEPTH_FRAME,
                       width=320, height=240, boxes=boxes)
        self.box_pub.publish(String(data=json.dumps(payload, separators=(',', ':'))))

    def odom(self, msg):
        msg.header.frame_id, msg.child_frame_id = 'odom_combined', 'base_footprint'
        t = seconds(msg.header.stamp)
        twist = msg.twist.twist
        if self.last_odom is not None and abs(twist.angular.z) > .05:
            slip = self.skid * twist.angular.z * self.skid_rng.normal(.12, .04)
            twist.angular.z += slip
            self.bias += slip * (t-self.last_odom)
        self.last_odom = t
        q = msg.pose.pose.orientation
        yaw2 = atan2(q.z, q.w) + self.bias/2
        q.z, q.w = sin(yaw2), cos(yaw2)
        msg.twist.covariance[0] = msg.twist.covariance[7] = .001
        msg.twist.covariance[35] = .5
        self.odom_pub.publish(msg)

    def imu(self, msg):
        msg.header.frame_id = 'gyro_link'
        msg.orientation_covariance[8] = msg.angular_velocity_covariance[8] = 1e-4
        self.imu_pub.publish(msg)


def main():
    import signal
    from rclpy.executors import ExternalShutdownException
    from rclpy.signals import SignalHandlerOptions

    # Finish the current conversion and any resulting publication before shutdown.
    stopping = False

    def request_stop(signum, frame):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Adapter()
    executor = rclpy.get_global_executor()
    executor.add_node(node)
    try:
        while not stopping and rclpy.ok():
            executor.spin_once(timeout_sec=.1)
    except ExternalShutdownException:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
