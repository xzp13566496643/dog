# Upstream source records

| Directory | Source | Base revision |
| --- | --- | --- |
| `slam/lightning_lm` | https://github.com/DeepRoboticsLab/lightning-lm-deep-robotics.git | `9eb9f9381ca5aea8d3d0008a3ca94e6265c9ecbf` |
| `nav/asa` | https://github.com/CUDDLIU/se2-nvblox-traversability.git | `90d644989d3884abf43158359e5d4d5f48922294` |
| `nav/nav2` | https://github.com/ros-navigation/navigation2.git | `a097086719c88f781aa59788eca29ac6ca5e56db` |
| `slam/nvblox/isaac_ros_common` | https://github.com/NVIDIA-ISAAC-ROS/isaac_ros_common.git | `fcf4d9e17f8f0a7f47f1d22d6a18421ce3768c01` |
| `slam/nvblox/isaac_ros_nitros` | https://github.com/NVIDIA-ISAAC-ROS/isaac_ros_nitros.git | `e3a29804b6de38fefbf7040864124d983bfceb6a` |
| `slam/nvblox/isaac_ros_nvblox` | https://github.com/NVIDIA-ISAAC-ROS/isaac_ros_nvblox.git | `3f3af8a6f8a3103913b73d4ea0ed6d8c4c1851c1` |
| `slam/nvblox/isaac_ros_nvblox/nvblox_ros/nvblox_core` | https://github.com/nvidia-isaac/nvblox.git | `669ff1071529ed3c7e811ab584572753eb82b71b` |
| `slam/nvblox/negotiated` | https://github.com/osrf/negotiated.git | `eac198b55dcd052af5988f0f174902913c5f20e7` |
| `slam/nvblox/third_party/stdgpu` | https://github.com/stotko/stdgpu.git | `71a5aef26626eda47d15e5f577ca3b1538ff996a` |
| `description` | https://github.com/DeepRoboticsLab/deep_robotics_model.git | `d1a3900e7faf7eda9e28f20715b42e871dbfd295` |
| `control/m20_sdk_deploy` | https://github.com/DeepRoboticsLab/sdk_deploy.git | `20279073bc43522aa06b0abf611bb2daaa53d87d` |

The source tree applies the original local ASA robot-start change, the nvblox transformer patch,
the CUDA 12.6 stdgpu compatibility fixes, and the optional subscriber-driven MPPI score publisher. Obsolete test datasets and JetPack-only LFS pointers are omitted. The demo was copied from scan64_Et1URL.
SQLite amalgamation is retained locally for nvblox. GXF x86_64 binaries are the upstream SDK assets,
not build outputs from the former workstation. The v1 mapping build targets x86_64.

## Third-party license boundaries

This software contains source code provided by NVIDIA Corporation. The vendored Isaac ROS
Common and NITROS components, including the GXF assets, retain their upstream license terms.
See the [Isaac ROS Common license](slam/nvblox/isaac_ros_common/LICENSE) and
[NITROS license](slam/nvblox/isaac_ros_nitros/LICENSE). Other bundled components retain the
licenses and notices shipped in their respective directories.

- SCAN-Planner（Apache-2.0）使用 [ROS 2 社区移植](https://github.com/wuyi2121/SCAN-Planner/tree/d0b921c9b05a6d291d144d60882b2e0e88d2c0e0) 的规划源码，保存在 `nav/scan_planner`，保留原项目 LICENSE / NOTICE。
