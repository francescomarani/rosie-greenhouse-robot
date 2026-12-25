"""Box detector and tracker. The box size defaults to the boxes of the real greenhouse."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    box_size = {
        name: ParameterValue(LaunchConfiguration(name), value_type=float)
        for name in ("box_length", "box_width")
    }
    return LaunchDescription(
        [
            DeclareLaunchArgument("box_length", default_value="1.03"),  # [m]
            DeclareLaunchArgument("box_width", default_value="0.20"),  # [m]
            Node(
                package="greenhouse_box_detector",
                executable="greenhouse_box_detector_node",
                name="greenhouse_box_detector_node",
                output="screen",
                parameters=[box_size],
            ),
            Node(
                package="greenhouse_box_detector",
                executable="greenhouse_box_tracker_node",
                name="greenhouse_box_tracker_node",
                output="screen",
                parameters=[
                    {
                        "input_topic": "/greenhouse_boxes",
                        "output_topic": "/tracked_greenhouse_boxes",
                        "min_observations": 1,
                    }
                ],
            ),
        ]
    )
