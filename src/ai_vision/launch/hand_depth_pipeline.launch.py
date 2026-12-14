"""Launch the RealSense driver, relay, YOLO, and hand depth extractor."""

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessStart
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node


def generate_launch_description():
    """Start the RealSense driver and processing nodes."""
    default_model_path = os.path.join(
        get_package_share_directory('ai_vision'),
        'models',
        'open_hand_yolov8n_ncnn_model',
        'best_ncnn_model',
    )

    realsense_driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('realsense2_camera'),
                'launch',
                'rs_launch.py',
            )
        ),
        launch_arguments={
            'align_depth.enable': 'true',
            'depth_module.depth_profile': '1280,720,30',
            'rgb_camera.color_profile': '1280,720,30',
        }.items(),
    )

    real_sense_node = Node(
        package='ai_vision',
        executable='real_sense_node',
        name='realsense_relay_node',
        output='screen',
    )
    yolo_node = Node(
        package='ai_vision',
        executable='yolo_node',
        name='yolo_node',
        parameters=[{'model_path': LaunchConfiguration('model_path')}],
        output='screen',
    )
    depth_extractor_node = Node(
        package='ai_vision',
        executable='depth_extractor',
        name='hand_depth_extractor_node',
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'model_path',
            default_value=default_model_path,
            description='Path to an NCNN model directory or .pt weights file.',
        ),
        RegisterEventHandler(
            OnProcessStart(
                target_action=real_sense_node,
                on_start=[yolo_node],
            )
        ),
        RegisterEventHandler(
            OnProcessStart(
                target_action=yolo_node,
                on_start=[depth_extractor_node],
            )
        ),
        realsense_driver,
        real_sense_node,
    ])
