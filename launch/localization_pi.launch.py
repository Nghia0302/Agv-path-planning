"""Chạy định vị trên Pi với scan từ driver LiDAR cùng máy."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


WORKSPACE = Path(__file__).resolve().parents[1]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'map',
            default_value=str(WORKSPACE / 'maps' / 'khu_rong_vet_do_thu.yaml'),
            description='Bản đồ tĩnh YAML dùng cho AMCL và GUI.',
        ),
        DeclareLaunchArgument(
            'scan_source', default_value='/scan',
            description='Topic LaserScan từ driver trên Pi.',
        ),
        Node(
            package='topic_tools', executable='relay', output='screen',
            arguments=[LaunchConfiguration('scan_source'), '/scan_live'],
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(
                WORKSPACE / 'src' / 'car_bringup' / 'launch' / 'lidar_tf.launch.py'
            )),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(Path(__file__).with_name('localization_clean.launch.py'))),
            launch_arguments={'map': LaunchConfiguration('map'), 'scan': '/scan_live'}.items(),
        ),
    ])
