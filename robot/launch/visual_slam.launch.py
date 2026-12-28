"""RGB-D + inertial mapping alongside the navigation stack. No motion or TF ownership."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('camera', choices=['astra', 'fortress']),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('database_path', default_value='', description='Empty: in-memory graph'),
        OpaqueFunction(function=stack),
    ])


def stack(context):
    sim_time = IfCondition(LaunchConfiguration('use_sim_time')).evaluate(context)
    astra = LaunchConfiguration('camera').perform(context) == 'astra'
    nodes = []
    if astra:
        # Only this branch needs registration. Keep the metric depth input to fusion intact.
        for channel in ('color', 'depth'):
            camera = '/camera/' + channel
            nodes.append(Node(
                namespace='vision/' + channel, name='rectify_' + channel, package='image_proc',
                executable='rectify_node', parameters=[dict(use_sim_time=sim_time,
                                                             interpolation=0 if channel == 'depth' else 1)],
                remappings=[('image', camera + '/image_raw'), ('camera_info', camera + '/camera_info')]))
        nodes.append(Node(
            namespace='vision', name='register', package='depth_image_proc', executable='register_node',
            parameters=[dict(use_sim_time=sim_time, use_rgb_timestamp=False)],
            remappings=[('depth/camera_info', '/camera/depth/camera_info'),
                        ('rgb/camera_info', '/camera/color/camera_info')]))

    images = [('rgb/image', '/vision/color/image_rect' if astra else '/camera/color/image_raw'),
              ('rgb/camera_info', '/camera/color/camera_info'),
              ('depth/image', '/vision/depth_registered/image_rect' if astra else '/camera/depth/image_raw')]
    common = dict(use_sim_time=sim_time, frame_id='base_footprint', publish_tf=False, qos=2,
                  approx_sync=True, approx_sync_max_interval=0.035)
    nodes.append(Node(
        namespace='vision', name='rgbd_odometry', package='rtabmap_odom', executable='rgbd_odometry',
        parameters=[{**common, 'odom_frame_id': 'visual_odom', 'publish_null_when_lost': False,
                     'Reg/Force3DoF': 'true', 'Odom/Strategy': '1', 'Vis/CorType': '1',
                     'Odom/ResetCountdown': '5', 'Vis/MinInliers': '12', 'Vis/EstimationType': '0'}],
        remappings=images + [('odom', '/vision/vo')]))

    # Use the time-aligned EKF TF, never compete with the navigation map publisher.
    nodes.append(Node(
        namespace='vision', name='rtabmap', package='rtabmap_slam', executable='rtabmap',
        parameters=[{**common, 'map_frame_id': 'vision_map', 'subscribe_depth': True,
                     'subscribe_rgb': True, 'odom_frame_id': 'odom_combined', 'subscribe_scan': True,
                     'database_path': LaunchConfiguration('database_path').perform(context),
                     'Reg/Force3DoF': 'true', 'Grid/Sensor': '2', 'Grid/3D': 'false',
                     'Grid/NormalsSegmentation': 'false', 'Grid/MaxGroundHeight': '0.038',
                     'Grid/MaxObstacleHeight': '0.60', 'Grid/RangeMax': '2.6',
                     'Grid/RayTracing': 'true'}],
        remappings=images + [('scan', '/scan_static')]))
    return nodes
