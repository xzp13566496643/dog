import os
from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    gazebo_share = get_package_share_directory("m20_gazebo")
    default_root = Path(get_package_prefix("m20_mapping")).resolve().parents[1]
    root = Path(os.environ.get("M20_PROJECT_ROOT", default_root))
    (root / "outputs").mkdir(exist_ok=True)
    from tempfile import mkdtemp
    run = Path(mkdtemp(prefix="loc_", dir=root / "outputs"))
    lightning_share = get_package_share_directory("lightning")
    simulation_launch = os.path.join(gazebo_share, "launch", "simulation.launch.py")
    config = os.path.join(lightning_share, "config", "m20_pro.yaml")

    return LaunchDescription(
        [
            DeclareLaunchArgument("map_path", default_value=str(root / "map/demo/simple_building/lightning")),
            DeclareLaunchArgument("trajectory", default_value=str(run / "localization.tum")),
            DeclareLaunchArgument("lidar_lines", default_value="16"),
            DeclareLaunchArgument("lidar_columns", default_value="60"),
            DeclareLaunchArgument("lidar_rate", default_value="10"),
            DeclareLaunchArgument("use_ros2_control", default_value="true"),
            DeclareLaunchArgument("control_mode", default_value="rl"),
            DeclareLaunchArgument("fixed_robot", default_value="false"),
            DeclareLaunchArgument("gui", default_value="true"),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(simulation_launch),
                launch_arguments={
                    "lidar_lines": LaunchConfiguration("lidar_lines"),
                    "lidar_columns": LaunchConfiguration("lidar_columns"),
                    "lidar_rate": LaunchConfiguration("lidar_rate"),
                    "use_ros2_control": LaunchConfiguration("use_ros2_control"),
                    "control_mode": LaunchConfiguration("control_mode"),
                    "fixed_robot": LaunchConfiguration("fixed_robot"),
                    "gui": LaunchConfiguration("gui"),
                }.items(),
            ),
            TimerAction(
                period=3.0,
                actions=[
                    Node(
                        package="lightning",
                        executable="run_loc_online",
                        arguments=[
                            "--config", config,
                            "--map_path", LaunchConfiguration("map_path"),
                            "--trajectory", LaunchConfiguration("trajectory"),
                            "--",
                        ],
                        output="screen",
                    )
                ],
            ),
        ]
    )
