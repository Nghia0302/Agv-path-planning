"""Khởi động RPLIDAR C1M1 thật qua USB và phát LaserScan lên /scan."""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    # Đặt serial_port theo adapter USB của LiDAR trên Pi.
    serial_port = LaunchConfiguration('serial_port')
    rviz = LaunchConfiguration('rviz')

    lidar = Node(
        package='sllidar_ros2',
        executable='sllidar_node',
        name='sllidar_node',
        output='screen',
        parameters=[{
            'channel_type': 'serial',
            'serial_port': ParameterValue(serial_port, value_type=str),
            'serial_baudrate': 460800,
            'frame_id': 'laser',  # Khung tọa độ của bản tin trên /scan.
            'inverted': False,
            'angle_compensate': True,
            'scan_mode': 'Standard',
            'use_sim_time': False,
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'serial_port', default_value='/dev/ttyUSB0',
            description='Cổng USB hoặc đường dẫn /dev/serial/by-id của LiDAR',
        ),
        DeclareLaunchArgument(
            'rviz', default_value='false',
            description='Mở RViz trên máy đang chạy launch khi đặt true',
        ),
        # Khi driver thoát vì mất kết nối hoặc lỗi USB, đóng phiên launch.
        RegisterEventHandler(OnProcessExit(
            target_action=lidar,
            on_exit=[EmitEvent(event=Shutdown(reason='LiDAR driver exited'))],
        )),
        lidar,
        Node(
            package='rviz2',
            executable='rviz2',
            name='lidar_view',
            output='screen',
            condition=IfCondition(rviz),
            arguments=['-d', PathJoinSubstitution([
                get_package_share_directory('sllidar_ros2'),
                'rviz', 'sllidar_ros2.rviz',
            ])],
        ),
    ])
