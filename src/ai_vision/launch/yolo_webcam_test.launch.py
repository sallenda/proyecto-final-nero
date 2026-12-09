"""Launch the webcam and YOLO with an on-screen detection preview."""

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import EnvironmentVariable, LaunchConfiguration

from launch_ros.actions import Node


def generate_launch_description():
    """Create a standalone webcam and YOLO test pipeline."""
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
        DeclareLaunchArgument(
            'camera_index',
            default_value='6',
            description='OpenCV index of the webcam.',
        ),
        DeclareLaunchArgument(
            'display',
            default_value=EnvironmentVariable('DISPLAY', default_value=':0'),
            description='Desktop display used for the YOLO preview window.',
        ),
        SetEnvironmentVariable(
            name='DISPLAY',
            value=LaunchConfiguration('display'),
        ),
        Node(
            package='ai_vision',
            executable='web_cam_node',
            name='web_cam_node',
            parameters=[{
                'camera_index': LaunchConfiguration('camera_index'),
                'display_image': False,
            }],
            output='screen',
        ),
        Node(
            package='ai_vision',
            executable='yolo_node',
            name='yolo_node',
            parameters=[{
                'model_path': LaunchConfiguration('model_path'),
                'display_image': True,
            }],
            output='screen',
        ),
    ])
