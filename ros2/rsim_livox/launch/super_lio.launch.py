from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import SetRemap
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    upstream = PathJoinSubstitution([FindPackageShare('super_lio'), 'launch', 'Livox_mid360.py'])
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='false'),
        GroupAction([
            SetRemap(src='/livox/lidar', dst='/rsim/livox/custom'),
            SetRemap(src='/livox/imu', dst='/rsim/livox/imu'),
            IncludeLaunchDescription(PythonLaunchDescriptionSource(upstream),
                                     launch_arguments={'rviz': LaunchConfiguration('rviz')}.items()),
        ]),
    ])
