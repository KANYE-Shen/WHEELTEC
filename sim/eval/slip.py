"""Compare same-window lidar alignment without fitting poses. See docs/slip.md."""
import argparse
from math import atan2, cos, sin

import numpy as np
from scipy.integrate import cumulative_trapezoid
from scipy.spatial import cKDTree


def endpoints(scan):
    r = np.asarray(scan.ranges)
    a = scan.angle_min + np.arange(len(r))*scan.angle_increment
    ok = np.isfinite(r) & (r >= scan.range_min) & (r <= scan.range_max)
    return np.column_stack((r[ok]*np.cos(a[ok]), r[ok]*np.sin(a[ok]))) + [.03163, .00009]


def integrate(trace):
    t, rate = trace.T
    return np.column_stack((t, cumulative_trapezoid(rate, t, initial=0.)))


def sample(trace, start, end):
    """Interpolate both endpoints; reject gaps longer than a scan period."""
    t = trace[:, 0]
    i = t.searchsorted(min(start, end), 'right') - 1
    j = t.searchsorted(max(start, end))
    if i < 0 or j == len(t) or np.any(np.diff(t[i:j+1]) > .100001):
        return None
    return np.array([np.interp([start, end], t, col) for col in trace[:, 1:].T]).T


def rotation(yaw):
    c, s = cos(yaw), sin(yaw)
    return np.array([[c, -s], [s, c]])


def compare(first, last, ekf, wheel_yaw):
    """Median nearest endpoint residual (m), holding all but one variable fixed."""
    dx, dy, yaw = ekf[1] - ekf[0]
    shift = rotation(-ekf[0, 2]) @ [dx, dy]
    tree = cKDTree(first)

    def error(angle, scale):
        projected = last @ rotation(angle).T + scale*shift
        return np.median(tree.query(projected)[0])

    return error(yaw, 1.), error(wheel_yaw, 1.), error(yaw, .9), error(yaw, 1.1)


def messages(path, types):
    import rosbag2_py as bag
    from rclpy.serialization import deserialize_message

    reader = bag.SequentialReader()
    reader.open(bag.StorageOptions(uri=path, storage_id='sqlite3'), bag.ConverterOptions('', ''))
    reader.set_filter(bag.StorageFilter(topics=list(types)))
    while reader.has_next():
        topic, raw, _ = reader.read_next()
        yield topic, deserialize_message(raw, types[topic])


def stamp(msg):
    t = msg.header.stamp
    return t.sec + t.nanosec*1e-9


def read_bag(path):
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu, LaserScan
    from tf2_msgs.msg import TFMessage

    types = {'/odom': Odometry, '/imu/data_raw': Imu, '/scan_static': LaserScan, '/tf': TFMessage}
    scans, poses, wheels, gyro = [], [], [], []
    for topic, msg in messages(path, types):
        if topic == '/tf':
            for tf in msg.transforms:
                if (tf.header.frame_id, tf.child_frame_id) == ('odom_combined', 'base_footprint'):
                    p, q = tf.transform.translation, tf.transform.rotation
                    poses.append((stamp(tf), p.x, p.y, 2*atan2(q.z, q.w)))
        elif topic == '/odom':
            wheels.append((stamp(msg), msg.twist.twist.angular.z))
        elif topic == '/imu/data_raw':
            gyro.append((stamp(msg), msg.angular_velocity.z))
        else:
            scans.append((stamp(msg), endpoints(msg)))
    for label, stream in [('EKF TF', poses), ('/odom', wheels), ('IMU', gyro), ('scan', scans)]:
        if len(stream) < 2 or np.any(np.diff([s[0] for s in stream]) <= 0):
            raise ValueError(f'{label}: need one continuous run with increasing source stamps')
    poses = np.array(poses)
    poses[:, 3] = np.unwrap(poses[:, 3])
    return scans, poses, integrate(np.array(wheels)), integrate(np.array(gyro))


def laser_slice(mm, k, pitch):
    """Depth pixels near the N10Plus plane; nominal mini_4wd mount, pitch down."""
    v, u = np.ogrid[:mm.shape[0], :mm.shape[1]]
    z = mm*.001
    down = z*(v-k[5])/k[4]
    height = .07670 - sin(pitch)*z - cos(pitch)*down
    ok = (mm >= 600) & (mm <= 2800) & (abs(height-.09292) <= .0055)
    x = .10709 + cos(pitch)*z - sin(pitch)*down
    y = .00032 + z*(k[2]-u)/k[0]
    return np.column_stack((x[ok], y[ok]))


def depth_residuals(path, scans, poses, pitch_deg):
    from sensor_msgs.msg import CameraInfo, Image

    times = np.array([t for t, _ in scans])
    k = None
    for _, msg in messages(path, {'/camera/depth/camera_info': CameraInfo,
                                  '/camera/depth/image_raw': Image}):
        if isinstance(msg, CameraInfo):
            k = msg.k
            continue
        t = stamp(msg)
        s, first = scans[np.argmin(abs(times-t))]
        ekf = sample(poses, s, t)
        if k is None or abs(s-t) > .05 or ekf is None or not len(first):
            continue
        if msg.encoding != '16UC1' or msg.is_bigendian:
            raise ValueError('expected little-endian 16UC1 depth in mm')
        mm = np.frombuffer(msg.data, np.uint16).reshape(msg.height, msg.step//2)[:, :msg.width]
        cloud = laser_slice(mm, k, np.radians(pitch_deg))
        if len(cloud) < 20:
            continue
        dx, dy, yaw = ekf[1] - ekf[0]
        projected = cloud @ rotation(yaw).T + rotation(-ekf[0, 2]) @ [dx, dy]
        tree = cKDTree(first)
        yield abs(t-s), np.median(tree.query(cloud)[0]), np.median(tree.query(projected)[0])


def evaluate(scans, poses, wheels, gyro):
    # The N10Plus contract is 10 Hz. Adjacent windows share only a boundary.
    for (t, first), (end, last) in zip(scans[::10], scans[10::10]):
        if abs(end-t-1) > .05 or not len(first) or not len(last):
            continue
        ekf, wheel, imu = (sample(stream, t, end) for stream in (poses, wheels, gyro))
        if ekf is None or wheel is None or imu is None:
            continue
        yaw_w, yaw_i = wheel[1, 0]-wheel[0, 0], imu[1, 0]-imu[0, 0]
        dx, dy, yaw_e = ekf[1]-ekf[0]
        yield (t, np.hypot(dx, dy), yaw_i, yaw_w-yaw_i, yaw_e-yaw_i,
               *compare(first, last, ekf, yaw_w))


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('bag')
    cli.add_argument('--csv', help='retain window residuals for diagnosis')
    cli.add_argument('--pitch-deg', type=float, help='also compare depth at this known camera pitch')
    args = cli.parse_args()
    data = read_bag(args.bag)
    rows = np.array(list(evaluate(*data)))
    print(f'{len(rows)}/{(len(data[0])-1)//10} usable windows')
    if not len(rows):
        cli.error('no synchronized windows')
    if args.csv:
        np.savetxt(args.csv, rows, delimiter=',', comments='', fmt='%.7f',
                   header='t_s,shift_m,gyro_rad,wheel_minus_gyro_rad,ekf_minus_gyro_rad,'
                          'ekf_m,wheel_yaw_m,short_m,long_m')
    turns = rows[np.abs(rows[:, 2]) >= .2]
    moves = rows[rows[:, 1] >= .10]
    print('turns:', len(turns), 'translations:', len(moves))
    if len(turns):
        print('turn median |yaw - gyro| deg [wheel, EKF]:',
              np.round(np.degrees(np.median(abs(turns[:, 3:5]), axis=0)), 3))
        print('turn median residual mm [wheel yaw, EKF]:',
              np.round(np.median(turns[:, [6, 5]], axis=0)*1000, 2))
    if len(moves):
        print('translation median residual mm [0.9, 1.0, 1.1]:',
              np.round(np.median(moves[:, [7, 5, 8]], axis=0)*1000, 2))
    if args.pitch_deg is not None:
        pairs = list(depth_residuals(args.bag, data[0], data[1], args.pitch_deg))
        if not pairs:
            cli.error('no synchronized depth slices')
        print('depth pairs:', len(pairs), 'p50/p95 [dt ms, uncorrected mm, EKF corrected mm]:')
        print(np.round(np.percentile(pairs, [50, 95], axis=0)*1000, 2))
