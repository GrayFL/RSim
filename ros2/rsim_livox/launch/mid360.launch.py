import time
from pathlib import Path
import math
import yaml

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def hardware(context, lidar_frame):
    mode = LaunchConfiguration('start_driver').perform(context)
    if mode == 'false':
        return []
    if mode == 'auto':
        import rclpy
        from rclpy.context import Context

        discovery = Context()
        rclpy.init(args=[], context=discovery)
        node = rclpy.create_node('mid360_discovery', context=discovery, use_global_arguments=False)
        try:
            deadline = time.monotonic() + 3
            while time.monotonic() < deadline:
                publishers = node.get_publishers_info_by_topic('/livox/lidar')
                if publishers:
                    if any(p.topic_type != 'sensor_msgs/msg/PointCloud2' for p in publishers):
                        raise RuntimeError('/livox/lidar requires the native driver in PointCloud2 mode (xfer_format=0)')
                    return [LogInfo(msg='Using the existing /livox/lidar publisher')]
                time.sleep(.1)
        finally:
            node.destroy_node()
            discovery.shutdown()
    return [Node(package='livox_ros_driver2', executable='livox_ros_driver2_node', output='screen',
                 parameters=[{'user_config_path': LaunchConfiguration('config'),
                              'frame_id': lidar_frame, 'xfer_format': 0}])]


def inputs(context):
    params = {key: float(LaunchConfiguration(key).perform(context))
              for key in ('stamp_offset_s', 'max_stamp_error_s')}
    path = LaunchConfiguration('mounts_file').perform(context)
    lidar_frame = 'livox_frame'
    if path:
        with Path(path).expanduser().open() as f:
            mounts = yaml.safe_load(f)['sensor_params']
        lidar = mounts['body_lidar']
        lidar_frame = lidar['ego_frame']
        params['base_frame'] = lidar['wrd_frame']
        for name in ('lidar', 'imu'):
            mount = mounts.get('body_' + name)
            if mount is None:
                continue
            if (set(mount) != {'wrd_frame', 'ego_frame', 'position', 'rotation'}
                    or mount['wrd_frame'] != params['base_frame'] or len(mount['position']) != 3
                    or len(mount['rotation']) != 3):
                raise ValueError('Livox mounts require a common base, xyz metres and xyz Euler degrees')
            values = mount['position'] + mount['rotation']
            if not all(type(v) in (int, float) and math.isfinite(v) for v in values):
                raise ValueError('Livox mount coordinates must be finite numbers')
            params[name + '_frame'] = mount['ego_frame']
            params[name + '_mount'] = list(map(float, values))
    return [*hardware(context, lidar_frame),
            Node(package='rsim_livox', executable='mid360_inputs', namespace='/rsim/livox', output='screen',
                 remappings=[('raw_points', '/livox/lidar'), ('raw_imu', '/livox/imu')],
                 parameters=[params])]


def generate_launch_description():
    config = PathJoinSubstitution([FindPackageShare('livox_ros_driver2'), 'config', 'MID360s_config.json'])
    relays = [
        ExecuteProcess(cmd=['python', '-m', 'rsim.drivers', 'ros-topic', '--topic',
                            '/rsim/livox/' + topic, '--kind', kind, '--history', history],
                       condition=IfCondition(LaunchConfiguration('serve_rig')), output='screen')
        for topic, kind, history in [('points_sensor', 'points', '16'), ('imu', 'imu', '64')]
    ]
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=config, description='Livox SDK network configuration JSON'),
        DeclareLaunchArgument('serve_rig', default_value='false',
                              description='Serve the RSim rig point cloud and IMU ports'),
        DeclareLaunchArgument('stamp_offset_s', description='Offset from device timestamps to ROS time, in seconds'),
        DeclareLaunchArgument('start_driver', default_value='auto', choices=['auto', 'true', 'false']),
        DeclareLaunchArgument('mounts_file', default_value='',
                              description='Direct base-relative sensor_params YAML for static TF and body cloud'),
        DeclareLaunchArgument('max_stamp_error_s', default_value='0.0'),
        OpaqueFunction(function=inputs),
        *relays,
    ])
