"""Launch the ai_vision camera detection and geometry pipeline."""

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription

from launch.actions import DeclareLaunchArgument

from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node


def generate_launch_description():
    """Create the pipeline nodes in dependency order."""
    default_model_path = os.path.join(
        get_package_share_directory('ai_vision'),
        'models',
        'open_hand_yolov8n_ncnn_model',
        'best_ncnn_model',
    )
    return LaunchDescription([
        DeclareLaunchArgument(
            'model_path',
            default_value=default_model_path,
            description='Path to an NCNN model directory or .pt weights file.',
        ),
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
            parameters=[{'model_path': LaunchConfiguration('model_path')}],
            output='screen',
        ),
        Node(
            package='ai_vision',
            executable='geometry_node',
            name='geometry_node',
            output='screen',
        ),
    ])
