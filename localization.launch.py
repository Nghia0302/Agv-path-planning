"""Khởi chạy định vị SLAM Toolbox trên pose graph đã lưu."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.events import matches_action
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition

WORKSPACE = Path(__file__).resolve().parent


def start_localization(context):
    # SLAM Toolbox cần basename của cả cặp .posegraph và .data.
    graph = Path(LaunchConfiguration('pose_graph').perform(context)).expanduser()
    if not graph.is_absolute():
        graph = WORKSPACE / graph
    for extension in ('.posegraph', '.data'):
        if not Path(f'{graph}{extension}').is_file():
            raise RuntimeError(f'Thiếu file {graph}{extension}.')

    localizer = LifecycleNode(
        package='slam_toolbox', executable='localization_slam_toolbox_node',
        name='slam_toolbox', namespace='', output='screen',
        parameters=[str(WORKSPACE / 'slam_localization.yaml'), {'map_file_name': str(graph)}],
    )

    def transition(transition_id):
        return EmitEvent(event=ChangeState(
            lifecycle_node_matcher=matches_action(localizer), transition_id=transition_id,
        ))

    return [
        RegisterEventHandler(OnStateTransition(
            target_lifecycle_node=localizer, start_state='configuring', goal_state='inactive',
            entities=[transition(Transition.TRANSITION_ACTIVATE)],
        )),
        localizer,
        transition(Transition.TRANSITION_CONFIGURE),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'pose_graph', default_value='maps/relocalize_20261208_145358',
            description='Đường dẫn pose graph đã lưu, bỏ đuôi .posegraph hoặc .data',
        ),
        OpaqueFunction(function=start_localization),
    ])
