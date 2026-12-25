"""AprilTag reader, climate data of the tagged box and the YOLO flower and insect detector."""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            Node(
                package="apriltag_detector_node",
                executable="apriltag_detector_node",
                name="apriltag_detector",
                output="screen",
            ),
            Node(
                package="apriltag_detector_node",
                executable="greenhouse_bridge.py",
                name="greenhouse_bridge",
                output="screen",
            ),
            Node(
                package="flower_detector_pkg",
                executable="flower_detector",
                name="flower_detector",
                output="screen",
            ),
        ]
    )
