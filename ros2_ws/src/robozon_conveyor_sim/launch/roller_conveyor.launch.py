from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    package_share = FindPackageShare("robozon_conveyor_sim")
    robot_xacro = PathJoinSubstitution([package_share, "urdf", "roller_conveyor.urdf.xacro"])
    rviz_config = PathJoinSubstitution([package_share, "rviz", "roller_conveyor.rviz"])
    node_config = PathJoinSubstitution([package_share, "config", "roller_conveyor.yaml"])
    object_catalog = PathJoinSubstitution([package_share, "config", "object_catalog.yaml"])

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "rviz",
                default_value="true",
                description="Start RViz with the conveyor scene.",
            ),
            DeclareLaunchArgument("belt_speed_mps", default_value="0.45"),
            DeclareLaunchArgument("spawn_rate_per_min", default_value="24.0"),
            DeclareLaunchArgument("tick_hz", default_value="60.0"),
            DeclareLaunchArgument("filter_angle_deg", default_value="45.0"),
            DeclareLaunchArgument("safety_gap_m", default_value="0.08"),
            DeclareLaunchArgument("stage_clearance_m", default_value="0.12"),
            DeclareLaunchArgument("use_mesh_markers", default_value="false"),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                output="screen",
                parameters=[{"robot_description": Command(["xacro ", robot_xacro])}],
            ),
            Node(
                package="robozon_conveyor_sim",
                executable="roller_conveyor_node",
                output="screen",
                parameters=[
                    node_config,
                    {
                        "catalog_path": object_catalog,
                        "belt_speed_mps": ParameterValue(
                            LaunchConfiguration("belt_speed_mps"), value_type=float
                        ),
                        "spawn_rate_per_min": ParameterValue(
                            LaunchConfiguration("spawn_rate_per_min"), value_type=float
                        ),
                        "tick_hz": ParameterValue(LaunchConfiguration("tick_hz"), value_type=float),
                        "filter_angle_deg": ParameterValue(
                            LaunchConfiguration("filter_angle_deg"), value_type=float
                        ),
                        "safety_gap_m": ParameterValue(
                            LaunchConfiguration("safety_gap_m"), value_type=float
                        ),
                        "stage_clearance_m": ParameterValue(
                            LaunchConfiguration("stage_clearance_m"), value_type=float
                        ),
                        "use_mesh_markers": ParameterValue(
                            LaunchConfiguration("use_mesh_markers"), value_type=bool
                        ),
                    },
                ],
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                arguments=["-d", rviz_config],
                condition=IfCondition(LaunchConfiguration("rviz")),
                output="screen",
            ),
        ]
    )
