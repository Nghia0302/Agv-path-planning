"""Định vị AMCL trên bản .pgm/.yaml, map_server phát /map tĩnh."""
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

WORKSPACE = Path(__file__).resolve().parents[1]


def start(context):
    yaml_file = Path(LaunchConfiguration('map').perform(context)).expanduser().resolve()
    if not yaml_file.is_file():
        raise RuntimeError(f'Không tìm thấy file map {yaml_file}.')
    config = str(WORKSPACE / 'config/amcl.yaml')
    nodes = ['map_server', 'amcl']
    return [
        Node(package='nav2_map_server', executable='map_server', name=nodes[0], output='screen',
             parameters=[{'yaml_filename': str(yaml_file), 'use_sim_time': False}]),
        Node(package='nav2_amcl', executable='amcl', name=nodes[1], output='screen',
             parameters=[config, {'scan_topic': LaunchConfiguration('scan')}],
             remappings=[('/amcl_pose', '/pose')]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_localization', output='screen',
             parameters=[{'autostart': True, 'node_names': nodes}]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map', description='Đường dẫn đến file map YAML đã làm sạch'),
        DeclareLaunchArgument('scan', default_value='/scan_live', description='Topic LiDAR thô'),
        OpaqueFunction(function=start),
    ])
