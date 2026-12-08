import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(get_package_share_directory("m20_nav"), "config", "navigation.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("map_frame", default_value="map"),
        DeclareLaunchArgument("execute_commands", default_value="false"),
        Node(
            package="m20_nav",
            executable="lightning_se2_bridge.py",
            parameters=[config, {
                "input_frame": LaunchConfiguration("map_frame"),
                "output_frame": LaunchConfiguration("map_frame"),
            }],
            output="screen",
        ),
        Node(
            package="m20_nav",
            executable="se2_cloud_bridge.py",
            parameters=[config],
            output="screen",
        ),
        Node(
            package="m20_nav",
            executable="se2_cmd_vel_bridge.py",
            parameters=[config],
            condition=IfCondition(LaunchConfiguration("execute_commands")),
            output="screen",
        ),
    ])
