"""Publish the measured transform from the axle midpoint to the RPLIDAR scan plane."""

import math

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    """Start the static transform publisher."""
    return LaunchDescription([
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='lidar_static_transform',
            # LiDAR is centered left to right, behind the axle, and faces rearward.
            arguments=[
                '--x', '-0.23',  # LiDAR lệch về sau so với gốc base_link.
                '--y', '0.0',
                '--z', '0.208',
                '--yaw', str(math.pi),
                '--frame-id', 'base_link',
                '--child-frame-id', 'laser',
            ],
        ),
    ])
