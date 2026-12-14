import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    nero_ctrl_share = get_package_share_directory("nero_ctrl")
    ai_vision_share = get_package_share_directory("ai_vision")

    nero_can_ctrl_ik = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                nero_ctrl_share,
                "launch",
                "nero_can_ctrl_ik.launch.py",
            )
        ),
        launch_arguments={
            "can_usb_address": LaunchConfiguration("can_usb_address"),
        }.items(),
    )

    hand_depth_pipeline = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                ai_vision_share,
                "launch",
                "hand_depth_pipeline.launch.py",
            )
        )
    )

    follower_node = Node(
        package="nero_ctrl",
        executable="follower",
        name="follower_node",
        output="screen",
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "can_usb_address",
            default_value="3-3.4:1.0",
            description="USB bus address of the CAN adapter.",
        ),
        nero_can_ctrl_ik,
        hand_depth_pipeline,
        follower_node,
    ])
