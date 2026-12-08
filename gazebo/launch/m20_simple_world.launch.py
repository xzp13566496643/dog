import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, IfElseSubstitution, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    description_share = get_package_share_directory("m20_description")
    control_share = get_package_share_directory("m20_control")
    gazebo_share = get_package_share_directory("m20_gazebo")
    gazebo_ros_share = get_package_share_directory("gazebo_ros")

    world = os.path.join(gazebo_share, "worlds", "m20_simple_building.world")
    xacro_file = IfElseSubstitution(
        LaunchConfiguration("use_ros2_control"),
        os.path.join(control_share, "urdf", "M20.control.urdf.xacro"),
        os.path.join(description_share, "urdf", "M20.urdf.xacro"),
    )
    robot_description = ParameterValue(
        Command(
            [
                "xacro ", xacro_file,
                " enable_front_lidar:=true",
                " enable_rear_lidar:=", LaunchConfiguration("enable_rear_lidar"),
                " lidar_lines:=", LaunchConfiguration("lidar_lines"),
                " lidar_columns:=", LaunchConfiguration("lidar_columns"),
                " lidar_rate:=", LaunchConfiguration("lidar_rate"),
                " control_mode:=", LaunchConfiguration("control_mode"),
                " fixed_robot:=", LaunchConfiguration("fixed_robot"),
            ]
        ),
        value_type=str,
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("enable_rear_lidar", default_value="false"),
            DeclareLaunchArgument("lidar_lines", default_value="16"),
            DeclareLaunchArgument("lidar_columns", default_value="60"),
            DeclareLaunchArgument("lidar_rate", default_value="10"),
            DeclareLaunchArgument("use_ros2_control", default_value="true"),
            DeclareLaunchArgument("control_mode", default_value="rl"),
            DeclareLaunchArgument("fixed_robot", default_value="false"),
            DeclareLaunchArgument("spawn_x", default_value="0.0"),
            DeclareLaunchArgument("spawn_y", default_value="0.0"),
            DeclareLaunchArgument("spawn_z", default_value="0.20"),
            DeclareLaunchArgument("gui", default_value="true"),
            AppendEnvironmentVariable("GAZEBO_MODEL_PATH", os.path.join(gazebo_share, "models")),
            # Gazebo converts package://m20_description mesh URIs to
            # model://m20_description.  Add the directory that contains the
            # installed package share so gzclient can resolve the visual STL
            # files instead of showing only primitive collision geometry.
            AppendEnvironmentVariable("GAZEBO_MODEL_PATH", os.path.dirname(description_share)),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(gazebo_ros_share, "launch", "gazebo.launch.py")
                ),
                launch_arguments={
                    "world": world,
                    "verbose": "true",
                    "gui": LaunchConfiguration("gui"),
                    "pause": IfElseSubstitution(
                        LaunchConfiguration("use_ros2_control"), "true", "false"
                    ),
                }.items(),
            ),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                parameters=[{"robot_description": robot_description, "use_sim_time": True}],
                output="screen",
            ),
            Node(
                package="gazebo_ros",
                executable="spawn_entity.py",
                arguments=[
                    "-topic", "robot_description", "-entity", "m20",
                    "-x", LaunchConfiguration("spawn_x"),
                    "-y", LaunchConfiguration("spawn_y"),
                    "-z", LaunchConfiguration("spawn_z"),
                ],
                output="screen",
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(control_share, "launch", "control.launch.py")
                ),
                condition=IfCondition(LaunchConfiguration("use_ros2_control")),
                launch_arguments={
                    "control_mode": LaunchConfiguration("control_mode"),
                }.items(),
            ),
        ]
    )
