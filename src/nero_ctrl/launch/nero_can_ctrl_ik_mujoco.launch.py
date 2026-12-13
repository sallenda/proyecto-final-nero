from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "use_mujoco",
            default_value="true",
            choices=["true", "false"],
            description="Launch the MuJoCo node using display :0.",
        ),
        Node(
            package="nero_ctrl",
            executable="main_node",
            name="main_node",
            output="screen",
        ),
        Node(
            package="nero_ctrl",
            executable="ik_node",
            name="inverse_kinematics_node",
            output="screen",
            remappings=[("ik/joint_states", "/joint_states")],
        ),
        Node(
            package="nero_ctrl",
            executable="mujoco_node",
            name="mujoco_node",
            output="screen",
            additional_env={"DISPLAY": ":0"},
            condition=IfCondition(LaunchConfiguration("use_mujoco")),
        ),
    ])
