"""Box inspection: MoveIt for the arm, the arm view server and the patrol and inspect servers."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, SetParameter
from launch_ros.substitutions import FindPackageShare


def include(package, launch_file):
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
        launch_arguments={"use_sim_time": LaunchConfiguration("use_sim_time")}.items(),
    )


def generate_launch_description():
    inspect = Node(
        package="greenhouse_exploration",
        executable="inspect_node",
        name="inspect_node",
        output="screen",
        parameters=[
            {
                "navigate_action_name": "navigate_to_pose",
                "arm_view_action_name": "/arm_scan/move_view",
                "global_frame": "map",
                "default_long_side": 1.10,  # [m]
                "default_short_side": 0.25,  # [m]
                "standoff_distance": 0.45,  # [m]
                "goal_timeout": 90.0,  # [s]
                "side_view_duration": 5.0,  # [s]
                "inside_view_duration": 5.0,  # [s]
                "arm_velocity_scale": 0.16,
                "arm_acceleration_scale": 0.12,
            }
        ],
    )
    patrol = Node(
        package="greenhouse_exploration",
        executable="patrol_node",
        name="patrol_node",
        output="screen",
        parameters=[
            {
                "box_topic": "/tracked_greenhouse_boxes",
                "inspect_action_name": "/inspect_box",
                "standoff_distance": 0.45,  # [m]
                "inspect_goal_timeout": 90.0,  # [s]
            }
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            SetParameter(name="use_sim_time", value=LaunchConfiguration("use_sim_time")),
            include("mirte_moveit_config", "move_group_arm_scan.launch.py"),
            include("mirte_arm_scan", "arm_named_view_server.launch.py"),
            inspect,
            patrol,
        ]
    )
