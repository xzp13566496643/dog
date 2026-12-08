from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import LaunchConfigurationEquals
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    manager = LaunchConfiguration("controller_manager")
    timeout = LaunchConfiguration("controller_manager_timeout")

    return LaunchDescription(
        [
            DeclareLaunchArgument("controller_manager", default_value="/controller_manager"),
            DeclareLaunchArgument("controller_manager_timeout", default_value="30"),
            DeclareLaunchArgument(
                "control_mode",
                default_value="rl",
                description="rl uses the official M20 policy; basic keeps the test controller",
            ),
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=[
                    "joint_state_broadcaster",
                    "wheel_effort_controller",
                    "leg_trajectory_controller",
                    "--controller-manager",
                    manager,
                    "--controller-manager-timeout",
                    timeout,
                ],
                condition=LaunchConfigurationEquals("control_mode", "basic"),
                output="screen",
            ),
            Node(
                package="m20_control",
                executable="wheel_velocity_bridge.py",
                name="m20_wheel_velocity_bridge",
                condition=LaunchConfigurationEquals("control_mode", "basic"),
                output="screen",
            ),
            Node(
                package="m20_control",
                executable="initial_joint_command.py",
                name="m20_initial_joint_command",
                condition=LaunchConfigurationEquals("control_mode", "basic"),
                output="screen",
            ),
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=[
                    "joint_state_broadcaster",
                    "m20_hybrid_pd_controller",
                    "--controller-manager",
                    manager,
                    "--controller-manager-timeout",
                    timeout,
                ],
                condition=LaunchConfigurationEquals("control_mode", "rl"),
                output="screen",
            ),
            Node(
                package="m20_control",
                executable="m20_rl_gazebo_bridge.py",
                name="m20_rl_gazebo_bridge",
                parameters=[{"use_sim_time": True}],
                condition=LaunchConfigurationEquals("control_mode", "rl"),
                output="screen",
            ),
            Node(
                package="m20_sdk_deploy",
                executable="rl_deploy",
                name="rl_deploy",
                condition=LaunchConfigurationEquals("control_mode", "rl"),
                output="screen",
            ),
            Node(
                package="m20_control",
                executable="unpause_when_ready.py",
                name="m20_unpause_when_ready",
                output="screen",
            ),
        ]
    )
