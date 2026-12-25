"""SLAM Toolbox and Nav2, so the robot can map the greenhouse and drive in it."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from nav2_common.launch import RewrittenYaml


def relay(source, target):
    return Node(
        package="topic_tools", executable="relay", arguments=[source, target], output="screen"
    )


def same_frame(parent, child):
    """Publish `child` as another name for the frame `parent`."""
    return Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        arguments=["0", "0", "0", "0", "0", "0", parent, child],
        output="screen",
    )


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")
    ekf = LaunchConfiguration("ekf")

    # SLAM Toolbox gives /map and map -> odom, so no map server or AMCL is needed.
    slam_toolbox = Node(
        package="slam_toolbox",
        executable="async_slam_toolbox_node",
        name="slam_toolbox",
        output="screen",
        parameters=[
            {
                "use_sim_time": use_sim_time,
                "mode": "mapping",
                "map_frame": "map",
                "odom_frame": "odom",
                "base_frame": "base_footprint",
                "scan_topic": "/scan",
                "resolution": 0.05,  # [m/cell]
                "max_laser_range": 20.0,  # [m]
                "min_laser_range": 0.22,  # [m]
                "map_update_interval": 1.0,  # [s]
                "transform_publish_period": 0.02,  # [s]
            }
        ],
    )
    # Gives /odometry/filtered and odom -> base_link.
    ekf_node = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        output="screen",
        parameters=[
            PathJoinSubstitution(
                [FindPackageShare("mirte_greenhouse_world"), "config", "ekf.yaml"]
            ),
            {"use_sim_time": use_sim_time},
        ],
        condition=IfCondition(ekf),
    )
    nav2_params = RewrittenYaml(
        source_file=PathJoinSubstitution(
            [
                FindPackageShare("mirte_navigation"),
                "params",
                "mirte_nav2_params.yaml",
            ]
        ),
        param_rewrites={
            "odom_topic": PythonExpression(
                ["'/odometry/filtered' if '", ekf, "' == 'true' else '/odom'"]
            )
        },
    )
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare("nav2_bringup"),
                    "launch",
                    "navigation_launch.py",
                ]
            )
        ),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "params_file": nav2_params,
            "autostart": "true",
        }.items(),
    )
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=[
            "-d",
            PathJoinSubstitution(
                [
                    FindPackageShare("nav2_bringup"),
                    "rviz",
                    "nav2_default_view.rviz",
                ]
            ),
        ],
        output="screen",
        condition=IfCondition(LaunchConfiguration("rviz")),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument("rviz", default_value="true"),
            DeclareLaunchArgument(
                "ekf",
                default_value="false",
                choices=["true", "false"],
                description="Combine wheel odometry and IMU. Start Gazebo with the same value.",
            ),
            DeclareLaunchArgument(
                "cmd_vel_topic",
                default_value="/mirte_base_controller/cmd_vel_unstamped",
                description="Topic on which the base controller takes velocity commands.",
            ),
            # Nav2 and SLAM Toolbox expect /odom, /cmd_vel and base_footprint.
            relay("/mirte_base_controller/odom", "/odom"),
            relay("/cmd_vel", LaunchConfiguration("cmd_vel_topic")),
            same_frame("base_link", "base_footprint"),
            same_frame("base_link", "base_frame"),
            ekf_node,
            slam_toolbox,
            # Give SLAM time to publish map -> odom before Nav2 starts.
            TimerAction(period=3.0, actions=[nav2, rviz]),
        ]
    )
