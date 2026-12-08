import os
from pathlib import Path
from datetime import datetime
import re
from uuid import uuid4

import yaml
from ament_index_python.packages import get_package_share_directory, get_package_prefix
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    TimerAction,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    nav_share = get_package_share_directory("m20_nav")
    gazebo_share = get_package_share_directory("m20_gazebo")
    mapping_share = get_package_share_directory("m20_mapping")
    asa_share = get_package_share_directory("m20_asa")
    default_root = Path(get_package_prefix("m20_mapping")).resolve().parents[1]
    root = Path(os.environ.get("M20_PROJECT_ROOT", default_root))
    lightning_share = get_package_share_directory("lightning")
    simulation_launch = os.path.join(gazebo_share, "launch", "simulation.launch.py")
    lightning_config = os.path.join(lightning_share, "config", "m20_pro.yaml")
    nvblox_config = os.path.join(nav_share, "config", "nvblox_sim.yaml")
    bridge_config = os.path.join(nav_share, "config", "navigation.yaml")
    terrain_config = os.path.join(mapping_share, "config", "se2_terrain_sim.yaml")
    rviz_config = os.path.join(mapping_share, "rviz", "m20_se2_mapping.rviz")

    def mapping_actions(context):
        name = LaunchConfiguration("map_id").perform(context)
        if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_.-]*", name):
            raise RuntimeError("map_id must be a portable directory name")
        runs = Path(LaunchConfiguration("map_root").perform(context)).expanduser().resolve()
        stage = runs / f".{name}.work"
        if (runs / name).exists():
            raise FileExistsError(runs / name)
        stage.mkdir(parents=True, exist_ok=False)
        work = stage / "lightning_work"
        work.mkdir()
        # Mapping publishes its ROS pose and scan without launching a second
        # viewer. Keep the upstream M20 preset intact for non-simulation runs.
        runtime_config = work / "m20_pro_runtime.yaml"
        with open(lightning_config, encoding="utf-8") as source:
            settings = yaml.safe_load(source)
        settings["system"]["with_ui"] = False
        runtime_config.write_text(yaml.safe_dump(settings, sort_keys=False), encoding="utf-8")
        mesh_path = stage / "se2" / "mesh.npz"
        live_dir = stage / "live" / uuid4().hex
        (stage / "se2").mkdir()
        print(f"Map session {name}; output on save: {runs / name}", flush=True)
        return [
            Node(
                package="lightning",
                executable="run_slam_online",
                cwd=str(work),
                arguments=[
                    "--config", str(runtime_config),
                    "--map_name", name,
                    "--rviz",
                    "--",
                ],
                output="screen",
            ),
            Node(
                package="nvblox_ros",
                executable="nvblox_node",
                name="nvblox_node",
                parameters=[nvblox_config, {
                    "global_frame": "map",
                    "pose_frame": "front_lidar_link",
                    "lidar_width": ParameterValue(
                        LaunchConfiguration("lidar_columns"), value_type=int),
                    "lidar_height": ParameterValue(
                        LaunchConfiguration("lidar_lines"), value_type=int),
                    # Preserve the complete traversed building for the global map.
                    "map_clearing_radius_m": 1000.0,
                    "layer_visualization_exclusion_radius_m": 0.0,
                    "static_mapper.workspace_bounds_max_height_m": 6.0,
                }],
                remappings=[
                    ("pointcloud", "/sim/front_lidar/points_filtered"),
                    ("pose", "/nvblox_lidar/pose"),
                ],
                output="screen",
            ),
            Node(
                package="m20_nav",
                executable="lightning_se2_bridge.py",
                name="lightning_se2_bridge",
                parameters=[bridge_config, {
                    "input_pose_topic": "/lightning/current_pose",
                    # The simulation adapter pre-transforms the cloud into
                    # imu_link, and the Lightning preset uses identity extrinsics.
                    "pose_to_body_translation": [-0.0632, 0.0268, -0.0435],
                    "input_frame": "map",
                    "output_frame": "map",
                }],
                output="screen",
            ),
            Node(
                package="m20_mapping",
                executable="start_se2_live_terrain.py",
                arguments=["--source", LaunchConfiguration("se2_source")],
                parameters=[terrain_config, {
                    "history_path": str(live_dir / "local_history.json"),
                    "output_json": str(live_dir / "latest_navmesh.json"),
                }],
                additional_env={"SE2_MAP_SESSION": live_dir.name},
                condition=IfCondition(LaunchConfiguration("start_live_traversability")),
                output="screen",
            ),
            Node(
                package="m20_mapping",
                executable="se2_mesh_recorder.py",
                name="se2_mesh_recorder",
                parameters=[{
                    "mesh_topic": "/nvblox_node/mesh",
                    "pose_topic": "/nvblox_lidar/pose",
                    "output_path": str(mesh_path),
                }],
                output="screen",
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                name="m20_se2_mapping_rviz",
                arguments=["-d", rviz_config, "-f", "map"],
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
            return [EmitEvent(event=Shutdown(
                reason="M20 failed to stand; SE(2) mapping will not start"))]
        return mapping_actions(context)

    return LaunchDescription([
        DeclareLaunchArgument("map_id", default_value=datetime.now().strftime("map_%Y%m%d_%H%M%S")),
        DeclareLaunchArgument("map_root", default_value=str(root / "map" / "runs")),
        DeclareLaunchArgument("se2_source", default_value=asa_share),
        DeclareLaunchArgument("start_live_traversability", default_value="true"),
        DeclareLaunchArgument("start_rviz", default_value="true"),
        DeclareLaunchArgument("auto_prepare_control", default_value="true"),
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("lidar_lines", default_value="64"),
        DeclareLaunchArgument("lidar_columns", default_value="120"),
        DeclareLaunchArgument("lidar_rate", default_value="10"),
        DeclareLaunchArgument("self_filter", default_value="true"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(simulation_launch),
            launch_arguments={
                "lidar_lines": LaunchConfiguration("lidar_lines"),
                "lidar_columns": LaunchConfiguration("lidar_columns"),
                "lidar_rate": LaunchConfiguration("lidar_rate"),
                "self_filter": LaunchConfiguration("self_filter"),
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
        TimerAction(
            period=4.0,
            actions=[OpaqueFunction(function=mapping_actions)],
            condition=UnlessCondition(LaunchConfiguration("auto_prepare_control")),
        ),
    ])
