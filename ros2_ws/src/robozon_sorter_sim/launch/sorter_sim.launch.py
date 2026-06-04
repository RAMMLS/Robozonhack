from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    package_share = FindPackageShare("robozon_sorter_sim")

    scenario_file = LaunchConfiguration("scenario_file")
    use_gazebo = LaunchConfiguration("use_gazebo")
    gazebo_headless = LaunchConfiguration("gazebo_headless")
    params_file = PathJoinSubstitution([package_share, "config", "sorter_params.yaml"])
    world_file = PathJoinSubstitution([package_share, "worlds", "sorter_center.sdf"])

    common_parameters = [
        params_file,
        {"scenario_file": scenario_file},
    ]

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "scenario_file",
                default_value="/workspace/simulation/scenarios/pzpn_warehouse.yaml",
                description="Path to sorter scenario YAML.",
            ),
            DeclareLaunchArgument(
                "use_gazebo",
                default_value="false",
                description="Start Gazebo scene with the logical ROS nodes.",
            ),
            DeclareLaunchArgument(
                "gazebo_headless",
                default_value="true",
                description="Run Gazebo server in headless mode when use_gazebo is true.",
            ),
            ExecuteProcess(
                cmd=["gz", "sim", "-s", "--headless-rendering", "-r", world_file],
                output="screen",
                condition=IfCondition(
                    PythonExpression(
                        [
                            "'",
                            use_gazebo,
                            "' == 'true' and '",
                            gazebo_headless,
                            "' == 'true'",
                        ]
                    )
                ),
            ),
            ExecuteProcess(
                cmd=["gz", "sim", "-r", world_file],
                output="screen",
                condition=IfCondition(
                    PythonExpression(
                        [
                            "'",
                            use_gazebo,
                            "' == 'true' and '",
                            gazebo_headless,
                            "' != 'true'",
                        ]
                    )
                ),
            ),
            Node(
                package="robozon_sorter_sim",
                executable="item_source_node",
                name="item_source_node",
                output="screen",
                parameters=common_parameters,
            ),
            Node(
                package="robozon_sorter_sim",
                executable="singulator_node",
                name="singulator_node",
                output="screen",
                parameters=common_parameters,
            ),
            Node(
                package="robozon_sorter_sim",
                executable="dws_scanner_node",
                name="dws_scanner_node",
                output="screen",
                parameters=common_parameters,
            ),
            Node(
                package="robozon_sorter_sim",
                executable="wms_route_planner_node",
                name="wms_route_planner_node",
                output="screen",
                parameters=common_parameters,
            ),
            Node(
                package="robozon_sorter_sim",
                executable="nbs_sorter_node",
                name="nbs_sorter_node",
                output="screen",
                parameters=common_parameters,
            ),
            Node(
                package="robozon_sorter_sim",
                executable="box_motion_node",
                name="box_motion_node",
                output="screen",
                parameters=[
                    *common_parameters,
                    {"enable_gazebo": use_gazebo},
                ],
            ),
            Node(
                package="robozon_sorter_sim",
                executable="conveyor_node",
                name="conveyor_node",
                output="screen",
                parameters=common_parameters,
            ),
            Node(
                package="robozon_sorter_sim",
                executable="metrics_node",
                name="metrics_node",
                output="screen",
                parameters=common_parameters,
            ),
            Node(
                package="robozon_sorter_sim",
                executable="performance_node",
                name="performance_node",
                output="screen",
                parameters=common_parameters,
            ),
        ]
    )
