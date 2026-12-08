import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    gazebo_share = get_package_share_directory("m20_gazebo")
    simulation_launch = os.path.join(gazebo_share, "launch", "m20_simple_world.launch.py")

    lidar_lines = LaunchConfiguration("lidar_lines")
    lidar_columns = LaunchConfiguration("lidar_columns")
    lidar_rate = LaunchConfiguration("lidar_rate")
    use_ros2_control = LaunchConfiguration("use_ros2_control")
    control_mode = LaunchConfiguration("control_mode")
    fixed_robot = LaunchConfiguration("fixed_robot")
    gui = LaunchConfiguration("gui")

    return LaunchDescription(
        [
            DeclareLaunchArgument("lidar_lines", default_value="16"),
            DeclareLaunchArgument("lidar_columns", default_value="60"),
            DeclareLaunchArgument("lidar_rate", default_value="10"),
            DeclareLaunchArgument("self_filter", default_value="true"),
            DeclareLaunchArgument("use_ros2_control", default_value="true"),
            DeclareLaunchArgument("control_mode", default_value="rl"),
            DeclareLaunchArgument("fixed_robot", default_value="false"),
            DeclareLaunchArgument("spawn_x", default_value="0.0"),
            DeclareLaunchArgument("spawn_y", default_value="0.0"),
            DeclareLaunchArgument("spawn_z", default_value="0.20"),
            DeclareLaunchArgument("gui", default_value="true"),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(simulation_launch),
                launch_arguments={
                    "lidar_lines": lidar_lines,
                    "lidar_columns": lidar_columns,
                    "lidar_rate": lidar_rate,
                    "use_ros2_control": use_ros2_control,
                    "control_mode": control_mode,
                    "fixed_robot": fixed_robot,
                    "spawn_x": LaunchConfiguration("spawn_x"),
                    "spawn_y": LaunchConfiguration("spawn_y"),
                    "spawn_z": LaunchConfiguration("spawn_z"),
                    "gui": gui,
                }.items(),
            ),
            Node(
                package="m20_gazebo",
                executable="gazebo_cloud_adapter",
                name="gazebo_cloud_adapter",
                parameters=[
                    {
                        "horizontal_samples": ParameterValue(lidar_columns, value_type=int),
                        "scan_rate": ParameterValue(lidar_rate, value_type=float),
                        "self_filter": ParameterValue(
                            LaunchConfiguration("self_filter"), value_type=bool),
                    }
                ],
                output="screen",
            ),
        ]
    )
