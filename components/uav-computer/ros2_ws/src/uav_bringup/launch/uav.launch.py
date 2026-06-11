from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "start_request_handler",
            default_value="false",
            description="Start the demo request publisher (disabled for flight safety)",
        ),
        Node(
            package="mission_manager",
            executable="mission_manager",
            name="mission_manager",
            output="screen",
        ),
        Node(
            package="request_handler",
            executable="request_handler",
            name="request_handler",
            output="screen",
            condition=IfCondition(LaunchConfiguration("start_request_handler")),
        ),
    ])
