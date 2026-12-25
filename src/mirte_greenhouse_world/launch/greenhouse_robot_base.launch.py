from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import PushRosNamespace, SetRemap
from launch_ros.substitutions import FindPackageShare
from launch_xml.launch_description_sources import XMLLaunchDescriptionSource


def generate_launch_description():
    machine_namespace = LaunchConfiguration("machine_namespace")
    hardware_namespace = LaunchConfiguration("hardware_namespace")
    use_base_pid_control = LaunchConfiguration("use_base_pid_control")
    launch_gripper_camera = LaunchConfiguration("launch_gripper_camera")
    launch_depth_camera = LaunchConfiguration("launch_depth_camera")
    launch_arm = LaunchConfiguration("launch_arm")

    frame_prefix = ""
    start_controller_manager = LaunchConfiguration("_start_controller_manager", default="false")
    start_state_publishers = LaunchConfiguration("_start_state_publishers", default="false")

    telemetrix = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare("mirte_telemetrix_cpp"),
                    "launch",
                    "telemetrix.launch.py",
                ]
            )
        ),
        launch_arguments={
            "config_path": PathJoinSubstitution(
                [
                    FindPackageShare("mirte_bringup"),
                    "telemetrix_config",
                    "mirte_master_config.yaml",
                ]
            ),
            "hardware_namespace": hardware_namespace,
            "frame_prefix": frame_prefix,
        }.items(),
    )

    ros2_control = GroupAction(
        [
            SetRemap(
                src="/mirte_base_controller/cmd_vel",
                dst="/mirte_base_controller/cmd_vel_unstamped",
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [
                            FindPackageShare("mirte_bringup"),
                            "launch",
                            "ros2_control.launch.py",
                        ]
                    )
                ),
                launch_arguments={
                    "frame_prefix": frame_prefix,
                    "use_base_pid_control": use_base_pid_control,
                }.items(),
            ),
        ]
    )

    state_publishers = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare("mirte_bringup"),
                    "launch",
                    "state_publishers.launch.py",
                ]
            )
        ),
        launch_arguments={"frame_prefix": frame_prefix}.items(),
    )

    base_control = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare("mirte_base_control"),
                    "launch",
                    "mirte_base.launch.py",
                ]
            )
        ),
        launch_arguments={
            "frame_prefix": frame_prefix,
            "start_controller_manager": start_controller_manager,
            "start_state_publishers": start_state_publishers,
            "use_pid_control": use_base_pid_control,
        }.items(),
    )

    lidar = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare("rplidar_ros"),
                    "launch",
                    "rplidar_c1_launch.py",
                ]
            )
        )
    )

    gripper_camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare("mirte_bringup"),
                    "launch",
                    "gripper_camera.launch.py",
                ]
            )
        ),
        condition=IfCondition(launch_gripper_camera),
    )

    depth_camera = IncludeLaunchDescription(
        XMLLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare("astra_camera"),
                    "launch",
                    "astra_pro_plus.launch.xml",
                ]
            )
        ),
        condition=IfCondition(launch_depth_camera),
    )

    arm_control = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare("mirte_master_arm_control"),
                    "launch",
                    "mirte_master_arm_control.launch.py",
                ]
            )
        ),
        launch_arguments={
            "frame_prefix": frame_prefix,
            "start_controller_manager": start_controller_manager,
            "start_state_publishers": start_state_publishers,
        }.items(),
        condition=IfCondition(launch_arm),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "machine_namespace",
                default_value="",
                description="Namespace for robot topics; keep empty for greenhouse Nav2.",
            ),
            DeclareLaunchArgument(
                "hardware_namespace",
                default_value="io",
                description="Namespace for the Telemetrix node and hardware peripherals.",
            ),
            DeclareLaunchArgument(
                "use_base_pid_control",
                default_value="true",
                description="Use speed PID control for the MIRTE base wheels.",
            ),
            DeclareLaunchArgument(
                "launch_gripper_camera",
                default_value="false",
                description="Start the gripper USB camera driver.",
            ),
            DeclareLaunchArgument(
                "launch_depth_camera",
                default_value="true",
                description="Start the Astra/depth camera driver.",
            ),
            DeclareLaunchArgument(
                "launch_arm",
                default_value="false",
                description="Start real arm controllers.",
            ),
            GroupAction(
                [
                    PushRosNamespace(machine_namespace),
                    telemetrix,
                    ros2_control,
                    state_publishers,
                    base_control,
                    lidar,
                    gripper_camera,
                    depth_camera,
                    arm_control,
                ]
            ),
        ]
    )
