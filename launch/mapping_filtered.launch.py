"""Tạo map qua scan_filter, xuất bản đồ đã làm sạch cho GUI và planner."""
from pathlib import Path
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import SetRemap

WORKSPACE = Path(__file__).resolve().parents[1]
MAPPING = WORKSPACE / 'mapping'
CONFIG = WORKSPACE / 'config'


def generate_launch_description():
    slam = Path(get_package_share_directory('slam_toolbox')) / 'launch' / 'online_async_launch.py'
    return LaunchDescription([
        DeclareLaunchArgument('scan', default_value='/scan_live',
                              description='Topic scan thô; dùng scan:=/scan nếu chạy cùng thiết bị LiDAR'),
        ExecuteProcess(cmd=[sys.executable, str(MAPPING / 'scan_filter.py'), '--ros-args',
                            '--params-file', str(CONFIG / 'scan_filter.yaml'), '-p',
                            ['input_topic:=', LaunchConfiguration('scan')]], output='screen'),
        GroupAction([
            SetRemap(src='/map', dst='/map_raw'),
            IncludeLaunchDescription(PythonLaunchDescriptionSource(str(slam)), launch_arguments={
                'slam_params_file': str(CONFIG / 'slam_filtered.yaml'),
                'use_sim_time': 'false',
            }.items()),
        ]),
        ExecuteProcess(cmd=[sys.executable, str(MAPPING / 'map_cleaner.py')], output='screen'),
    ])
