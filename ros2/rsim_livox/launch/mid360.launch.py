import time

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def hardware(context):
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
                              'frame_id': 'livox_frame', 'xfer_format': 0}])]


def generate_launch_description():
    config = PathJoinSubstitution([FindPackageShare('livox_ros_driver2'), 'config', 'MID360s_config.json'])
    relays = [
        ExecuteProcess(cmd=['python', '-m', 'rsim.drivers', 'ros-topic', '--topic',
                            '/rsim/livox/' + kind, '--kind', kind, '--history', history],
                       condition=IfCondition(LaunchConfiguration('serve_rig')), output='screen')
        for kind, history in [('points', '16'), ('imu', '64')]
    ]
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=config, description='Livox SDK network configuration JSON'),
        DeclareLaunchArgument('serve_rig', default_value='false',
                              description='Serve the RSim rig point cloud and IMU ports'),
        DeclareLaunchArgument('stamp_offset_s', description='Offset from device timestamps to ROS time, in seconds'),
        DeclareLaunchArgument('start_driver', default_value='auto', choices=['auto', 'true', 'false']),
        DeclareLaunchArgument('max_stamp_error_s', default_value='0.0'),
        OpaqueFunction(function=hardware),
        Node(package='rsim_livox', executable='mid360_inputs', namespace='/rsim/livox', output='screen',
             remappings=[('raw_points', '/livox/lidar'), ('raw_imu', '/livox/imu')],
             parameters=[{'stamp_offset_s': ParameterValue(LaunchConfiguration('stamp_offset_s'), value_type=float),
                          'max_stamp_error_s': ParameterValue(LaunchConfiguration('max_stamp_error_s'), value_type=float)}]),
        *relays,
    ])
