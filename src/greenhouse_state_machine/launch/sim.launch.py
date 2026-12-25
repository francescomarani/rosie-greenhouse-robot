"""The whole system in Gazebo."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def include(package, launch_file, **arguments):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare(package),
                    "launch",
                    launch_file,
                ]
            )
        ),
        launch_arguments=arguments.items(),
    )


def generate_launch_description():
    gazebo = include(
        "mirte_greenhouse_world",
        "greenhouse_gazebo.launch.py",
        world=LaunchConfiguration("world"),
        gui=LaunchConfiguration("gui"),
        ekf=LaunchConfiguration("ekf"),
    )
    slam = include(
        "mirte_greenhouse_world",
        "greenhouse_slam.launch.py",
        use_sim_time="true",
        rviz=LaunchConfiguration("rviz"),
        ekf=LaunchConfiguration("ekf"),
    )
    mission = include(
        "greenhouse_state_machine",
        "mission.launch.py",
        use_sim_time="true",
        start=LaunchConfiguration("start"),
        detection=LaunchConfiguration("detection"),
        box_length="1.10",  # [m] flower boxes of the simulated worlds
        box_width="0.25",  # [m]
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("world", default_value="small", choices=["small", "large"]),
            DeclareLaunchArgument(
                "gui", default_value="True", description="Open the Gazebo window."
            ),
            DeclareLaunchArgument("rviz", default_value="true"),
            DeclareLaunchArgument(
                "ekf",
                default_value="false",
                choices=["true", "false"],
                description="Combine wheel odometry and IMU in an extended Kalman filter.",
            ),
            DeclareLaunchArgument("start", default_value="false"),
            DeclareLaunchArgument("detection", default_value="false"),
            gazebo,
            TimerAction(period=5.0, actions=[slam]),
            TimerAction(period=5.0, actions=[mission]),
        ]
    )
