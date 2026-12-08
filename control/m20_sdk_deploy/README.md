# M20 SDK deployment for Gazebo

This package contains the M20 SDK state machine, ONNX policy and ROS 2
interfaces used by v1. Start `rl_deploy` through the project bringup launch.
Gazebo and the simulation control adapter are provided by `gazebo/` and
`control/m20_control/`. The old MuJoCo simulator and duplicate MJCF meshes
are intentionally not part of this Gazebo release. See the project
[README](../../README.md) and [source records](../../UPSTREAM.md).
