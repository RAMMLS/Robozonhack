from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    package_share = FindPackageShare("robozon_conveyor_sim")
    ros_gz_sim = FindPackageShare("ros_gz_sim")
    world = PathJoinSubstitution([package_share, "worlds", "roller_conveyor_physics.sdf"])

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "gui",
                default_value="true",
                description="Start Gazebo GUI. Set false for headless physics verification.",
            ),
            DeclareLaunchArgument(
                "demo_diverters",
                default_value="true",
                description="Command the three Gazebo divert stages for the C/D/B physics demo.",
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([ros_gz_sim, "launch", "gz_sim.launch.py"])
                ),
                launch_arguments={
                    "gz_args": [
                        PythonExpression(
                            [
                                "'-r ' if '",
                                LaunchConfiguration("gui"),
                                "' == 'true' else '-r -s '",
                            ]
                        ),
                        world,
                    ],
                    "on_exit_shutdown": "true",
                }.items(),
            ),
            Node(
                package="robozon_conveyor_sim",
                executable="divert_demo_controller",
                name="divert_demo_controller",
                output="screen",
                condition=IfCondition(LaunchConfiguration("demo_diverters")),
            ),
        ]
    )
