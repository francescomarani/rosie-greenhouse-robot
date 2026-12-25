import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")

    params = os.path.join(
        get_package_share_directory("mirte_arm_scan"),
        "config",
        "arm_named_views.yaml",
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="true",
                description="Use simulation clock.",
            ),
            Node(
                package="mirte_arm_scan",
                executable="arm_named_view_server",
                name="arm_named_view_server",
                output="screen",
                parameters=[
                    params,
                    {"use_sim_time": use_sim_time},
                ],
            ),
        ]
    )
