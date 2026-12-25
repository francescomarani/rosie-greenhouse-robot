"""Everything that runs on top of SLAM and Nav2, in simulation and on the robot."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def include(package, launch_file, **kwargs):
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
        **kwargs,
    )


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")
    sim_time = ParameterValue(use_sim_time, value_type=bool)

    box_detector = include("greenhouse_box_detector", "greenhouse_box_detector.launch.py")
    exploration = Node(
        package="greenhouse_exploration",
        executable="exploration_node",
        name="exploration_node",
        output="screen",
        parameters=[
            {
                "use_sim_time": sim_time,
                "map_topic": "/map",
                "box_topic": "/tracked_greenhouse_boxes",
                "navigate_action_name": "navigate_to_pose",
                "global_frame": "map",
                "robot_base_frame": "base_link",
                "nav_reject_retry_limit": 12,
                "nav_reject_retry_delay": 2.0,  # [s]
                "visited_goal_radius": 0.6,  # [m]
                "post_goal_settle_time": 2.0,  # [s]
                "map_update_wait_timeout": 4.0,  # [s]
            }
        ],
    )
    patrol = include(
        "greenhouse_state_machine",
        "patrol.launch.py",
        launch_arguments={"use_sim_time": use_sim_time}.items(),
    )
    detection = include(
        "mirte_greenhouse_world",
        "greenhouse_detection.launch.py",
        condition=IfCondition(LaunchConfiguration("detection")),
    )
    state_machine = Node(
        package="greenhouse_state_machine",
        executable="fsm_node",
        name="fsm_node",
        output="screen",
        parameters=[
            {
                "use_sim_time": sim_time,
                "START": ParameterValue(LaunchConfiguration("start"), value_type=bool),
            }
        ],
    )

    # The delays let each layer come up before the one that uses it.
    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument(
                "start",
                default_value="false",
                description="Start the mission without waiting for the web page.",
            ),
            DeclareLaunchArgument(
                "detection",
                default_value="false",
                description="Run the flower, insect and AprilTag detectors.",
            ),
            TimerAction(period=3.0, actions=[box_detector, exploration]),
            TimerAction(period=7.0, actions=[patrol]),
            TimerAction(period=10.0, actions=[state_machine]),
            TimerAction(period=11.0, actions=[detection]),
        ]
    )
