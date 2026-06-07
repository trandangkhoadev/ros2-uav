from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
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
        ),
    ])