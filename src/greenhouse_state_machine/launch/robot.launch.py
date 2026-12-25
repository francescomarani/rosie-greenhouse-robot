"""The laptop side on the real robot. The robot itself runs greenhouse_robot_base.launch.py."""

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
    slam = include(
        "mirte_greenhouse_world",
        "greenhouse_slam.launch.py",
        use_sim_time="false",
        rviz=LaunchConfiguration("rviz"),
        cmd_vel_topic="/mirte_base_controller/cmd_vel",
    )
    mission = include(
        "greenhouse_state_machine",
        "mission.launch.py",
        use_sim_time="false",
        detection=LaunchConfiguration("detection"),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("rviz", default_value="true"),
            DeclareLaunchArgument("detection", default_value="true"),
            slam,
            TimerAction(period=5.0, actions=[mission]),
        ]
    )
