import os
from pathlib import Path
from tempfile import mkdtemp

from ament_index_python.packages import get_package_prefix

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    GroupAction,
    IncludeLaunchDescription,
    RegisterEventHandler,
    TimerAction,
)
from launch.conditions import IfCondition, LaunchConfigurationEquals, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    nav_share = get_package_share_directory("m20_nav")
    gazebo_share = get_package_share_directory("m20_gazebo")
    root = Path(get_package_prefix("m20_nav")).resolve().parents[1]
    root = Path(os.environ.get("M20_PROJECT_ROOT", root)).resolve()
    demo = root / "map" / "demo" / "simple_building"
    (root / "outputs").mkdir(exist_ok=True)
    run = Path(mkdtemp(prefix="nav_", dir=root / "outputs"))
    asa_share = get_package_share_directory("m20_asa")
    lightning_share = get_package_share_directory("lightning")
    simulation_launch = os.path.join(gazebo_share, "launch", "simulation.launch.py")
    lightning_config = os.path.join(lightning_share, "config", "m20_pro.yaml")
    bridge_config = os.path.join(nav_share, "config", "navigation.yaml")
    nvblox_config = os.path.join(nav_share, "config", "nvblox_sim.yaml")
    mppi_config = RewrittenYaml(
        source_file=os.path.join(nav_share, "config", "mppi_sim.yaml"),
        param_rewrites={"global_frame": LaunchConfiguration("map_frame")},
        convert_types=True,
    )
    scan_config = os.path.join(nav_share, "config", "scan_sim.yaml")
    rviz_config = os.path.join(nav_share, "rviz", "m20_navigation.rviz")

    def navigation_actions():
        return [
            Node(
                package="lightning",
                executable="run_loc_online",
                arguments=[
                    "--config", lightning_config,
                    "--map_path", LaunchConfiguration("lightning_map"),
                    "--trajectory", LaunchConfiguration("trajectory"),
                    "--",
                ],
                output="screen",
            ),
            Node(
                package="m20_nav",
                executable="lightning_se2_bridge.py",
                name="lightning_se2_bridge",
                parameters=[bridge_config, {
                    "input_frame": LaunchConfiguration("map_frame"),
                    "output_frame": LaunchConfiguration("map_frame"),
                }],
                output="screen",
            ),
            Node(
                package="m20_nav",
                executable="se2_cloud_bridge.py",
                name="se2_cloud_bridge",
                parameters=[bridge_config],
                output="screen",
            ),
            Node(
                package="nvblox_ros",
                executable="nvblox_node",
                name="nvblox_node",
                parameters=[nvblox_config, {
                    "global_frame": LaunchConfiguration("map_frame"),
                    "pose_frame": "front_lidar_link",
                    "lidar_width": ParameterValue(
                        LaunchConfiguration("lidar_columns"), value_type=int),
                    "lidar_height": ParameterValue(
                        LaunchConfiguration("lidar_lines"), value_type=int),
                }],
                remappings=[
                    ("pointcloud", "/sim/front_lidar/points_filtered"),
                    ("pose", "/nvblox_lidar/pose"),
                ],
                condition=IfCondition(LaunchConfiguration("start_nvblox")),
                output="screen",
            ),
            Node(
                package="m20_nav",
                executable="start_se2_global_planner.py",
                arguments=[
                    "--source", LaunchConfiguration("se2_source"),
                    "--map", LaunchConfiguration("se2_map"),
                    "--frame", LaunchConfiguration("map_frame"),
                    "--robot-start", "--runtime", str(run / "asa"),
                ],
                condition=IfCondition(LaunchConfiguration("start_global_planner")),
                output="screen",
            ),
            GroupAction(
                condition=IfCondition(LaunchConfiguration("start_local_planner")),
                actions=[
                    Node(
                        package="m20_nav",
                        executable="se2_sim_local_planner.py",
                        parameters=[{
                            "map_frame": LaunchConfiguration("map_frame"),
                            "planner_rate_hz": ParameterValue(
                                LaunchConfiguration("local_planner_rate_hz"), value_type=float),
                        }],
                        condition=LaunchConfigurationEquals("local_planner_backend", "simple"),
                        output="screen",
                    ),
                    GroupAction(
                        condition=LaunchConfigurationEquals("local_planner_backend", "scan"),
                        actions=[
                            Node(
                                package="scan_planner",
                                executable="scan_planner_node",
                                namespace="m20_scan",
                                parameters=[scan_config, {
                                    "grid_map.frame_id": LaunchConfiguration("map_frame"),
                                }],
                                remappings=[
                                    ("body_pose", "/nvblox_lio/odom"),
                                    ("cloud", "/sim/front_lidar/points_filtered"),
                                    ("grid_map/occupancy", "/m20_nav/local_obstacles"),
                                    ("planning/local_path", "/m20_nav/local_path"),
                                ],
                                output="screen",
                            ),
                            Node(
                                package="scan_planner",
                                executable="closed_loop_controller",
                                namespace="m20_scan",
                                parameters=[scan_config],
                                remappings=[("body_pose", "/nvblox_lio/odom")],
                                output="screen",
                            ),
                            Node(
                                package="m20_nav",
                                executable="perception_status.py",
                                output="screen",
                            ),
                            Node(
                                package="m20_nav",
                                executable="se2_scan_adapter.py",
                                parameters=[{"map_frame": LaunchConfiguration("map_frame"),
                                             "use_sim_time": True}],
                                output="screen",
                            ),
                        ],
                    ),
                    GroupAction(
                        condition=LaunchConfigurationEquals("local_planner_backend", "mppi"),
                        actions=[
                            Node(
                                package="nav2_controller",
                                executable="controller_server",
                                parameters=[mppi_config],
                                remappings=[
                                    ("cmd_vel", "/m20_nav/mppi_raw_cmd_vel"),
                                ],
                                output="screen",
                            ),
                            Node(
                                package="nav2_lifecycle_manager",
                                executable="lifecycle_manager",
                                name="mppi_lifecycle_manager",
                                parameters=[{"autostart": True,
                                             "node_names": ["controller_server"]}],
                                output="screen",
                            ),
                            Node(
                                package="m20_nav",
                                executable="se2_mppi_adapter.py",
                                parameters=[{"map_frame": LaunchConfiguration("map_frame"),
                                             "use_sim_time": True}],
                                output="screen",
                            ),
                        ],
                    ),
                ],
            ),
            Node(
                package="m20_nav",
                executable="se2_cmd_vel_bridge.py",
                name="se2_cmd_vel_bridge",
                parameters=[bridge_config],
                condition=IfCondition(LaunchConfiguration("execute_commands")),
                output="screen",
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                name="m20_navigation_rviz",
                arguments=["-d", rviz_config],
                condition=IfCondition(LaunchConfiguration("start_rviz")),
                output="screen",
            ),
        ]

    prepare_control = Node(
        package="m20_control",
        executable="prepare_rl_control.py",
        name="m20_prepare_rl_control",
        parameters=[{"timeout_s": 60.0, "stable_s": 1.0}],
        condition=IfCondition(LaunchConfiguration("auto_prepare_control")),
        output="screen",
    )

    def start_after_control(event, context):
        if event.returncode != 0:
            return [
                EmitEvent(event=Shutdown(
                    reason="M20 failed to stand; localization and navigation will not start")),
            ]
        return navigation_actions()

    return LaunchDescription([
        DeclareLaunchArgument("lightning_map", default_value=str(demo / "lightning")),
        DeclareLaunchArgument("trajectory", default_value=str(run / "localization.tum")),
        DeclareLaunchArgument("se2_source", default_value=asa_share),
        DeclareLaunchArgument("se2_map", default_value=str(demo / "se2")),
        DeclareLaunchArgument("map_frame", default_value="map"),
        DeclareLaunchArgument("start_global_planner", default_value="true"),
        DeclareLaunchArgument("start_local_planner", default_value="true"),
        DeclareLaunchArgument("local_planner_backend", default_value="mppi",
                              choices=["simple", "mppi", "scan"]),
        DeclareLaunchArgument("local_planner_rate_hz", default_value="20.0",
                              description="Replanning frequency of the simple Gazebo follower"),
        DeclareLaunchArgument("start_nvblox", default_value="false"),
        DeclareLaunchArgument("execute_commands", default_value="false"),
        DeclareLaunchArgument("start_rviz", default_value="true"),
        DeclareLaunchArgument("auto_prepare_control", default_value="true"),
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("lidar_lines", default_value="64"),
        DeclareLaunchArgument("lidar_columns", default_value="120"),
        DeclareLaunchArgument("lidar_rate", default_value="10"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(simulation_launch),
            launch_arguments={
                "lidar_lines": LaunchConfiguration("lidar_lines"),
                "lidar_columns": LaunchConfiguration("lidar_columns"),
                "lidar_rate": LaunchConfiguration("lidar_rate"),
                "use_ros2_control": "true",
                "control_mode": "rl",
                "fixed_robot": "false",
                "gui": LaunchConfiguration("gui"),
            }.items(),
        ),
        prepare_control,
        RegisterEventHandler(
            OnProcessExit(target_action=prepare_control, on_exit=start_after_control),
            condition=IfCondition(LaunchConfiguration("auto_prepare_control")),
        ),
        # Manual-control fallback for debugging.
        TimerAction(
            period=4.0,
            actions=navigation_actions(),
            condition=UnlessCondition(LaunchConfiguration("auto_prepare_control")),
        ),
    ])
