"""Gazebo with a greenhouse world and the MIRTE Master in its corner."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, NotSubstitution, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

GAZEBO_PLUGINS = "/opt/ros/humble/lib:/usr/lib/x86_64-linux-gnu/gazebo-11/plugins:"


def generate_launch_description():
    world_file = PathJoinSubstitution(
        [
            FindPackageShare("mirte_greenhouse_world"),
            "worlds",
            ["greenhouse_", LaunchConfiguration("world"), ".world"],
        ]
    )
    mirte_in_gazebo = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare("mirte_gazebo"),
                    "launch",
                    "gazebo_mirte_master_empty.launch.xml",
                ]
            )
        ),
        launch_arguments={
            "world": world_file,
            "x": "0.5",  # [m] start pose, clear of the flower boxes
            "y": "0.5",  # [m]
            "z": "0.1",  # [m]
            "yaw": "0.0",  # [rad]
            "lidar_enable": "True",
            "sonar_enable": "True",
            "depth_camera_enable": "True",
            "arm_enable": "True",
            "gui": LaunchConfiguration("gui"),
            "publish_odom_tf": NotSubstitution(LaunchConfiguration("ekf")),
        }.items(),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "world",
                default_value="small",
                choices=["small", "large"],
                description="small: 5 x 10 m with 9 boxes. large: 5 x 15 m with 10 boxes.",
            ),
            DeclareLaunchArgument(
                "gui", default_value="True", description="Open the Gazebo window."
            ),
            DeclareLaunchArgument(
                "ekf",
                default_value="false",
                choices=["true", "false"],
                description="Leave the transform odom -> base_link to the EKF.",
            ),
            SetEnvironmentVariable("GAZEBO_PLUGIN_PATH", GAZEBO_PLUGINS),
            mirte_in_gazebo,
        ]
    )
