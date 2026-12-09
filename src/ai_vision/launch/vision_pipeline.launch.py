"""Launch the ai_vision camera detection and geometry pipeline."""

from launch import LaunchDescription

from launch_ros.actions import Node


def generate_launch_description():
    """Create the pipeline nodes in dependency order."""
    return LaunchDescription([
        Node(
            package='ai_vision',
            executable='web_cam_node',
            name='web_cam_node',
            output='screen',
        ),
        Node(
            package='ai_vision',
            executable='real_sense_node',
            name='closest_hand_tracker_node',
            output='screen',
        ),
        Node(
            package='ai_vision',
            executable='yolo_node',
            name='yolo_node',
            output='screen',
        ),
        Node(
            package='ai_vision',
            executable='geometry_node',
            name='geometry_node',
            output='screen',
        ),
    ])
