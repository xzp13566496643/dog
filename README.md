# M20 Gazebo 建图与导航 V1

Ubuntu 22.04 x86_64、ROS 2 Humble、Gazebo Classic 11。工程内包含 M20 模型、RL、Lightning-LM、nvblox、ASA 和 Nav2 MPPI 的所需源码及一套演示地图。不需要克隆任何同级工作区。

| 目录 | 职责 |
| --- | --- |
| `description/` | URDF、Xacro、机器人网格、雷达与 IMU |
| `gazebo/` | 双层场景、简化碰撞模型、仿真传感器及机身过滤 |
| `control/` | ROS 2 Control、键盘、M20 SDK/RL 和 drdds |
| `slam/` | Lightning-LM、nvblox 和地图保存 |
| `nav/` | ASA、Nav2 控制器/MPPI、本项目路径适配与速度桥 |
| `bringup/` | 启动 Gazebo、建图、定位、导航 |
| `map/` | 演示地图与每次独立建图的结果 |
| `tools/` | 速度测量和 MPPI 评分记录 |

## 1. 使用演示地图导航

先安装 ROS 2 Humble，配置 ROS 和 Ubuntu 软件源。在工程根目录执行：

```bash
bash scripts/install_deps.sh nav
M20_BUILD_JOBS=2 bash scripts/build.sh nav
source scripts/setup.bash
export ROS_DOMAIN_ID=1

# execute_commands 默认为 false，只有设 true 才将导航速度交给 RL。
ros2 launch m20_bringup navigation.launch.py execute_commands:=true
```

默认加载 `map/demo/simple_building`，采用 Lightning 定位、ASA 全局路径和 MPPI 局部跟踪，不启动 nvblox。等全局规划器显示「就绪」，用 RViz 的 **Publish Point** 点击同一楼层的绿色地面。MPPI 只接受平地路线。导航运行时不要同时启用键盘速度发布。仅仿真可用 `ros2 launch m20_bringup simulation.launch.py`，然后在已配置的第二个终端运行 `ros2 run m20_control m20_keyboard_teleop`，按 `1` 站立，再按 `2` 进入 RL。

导航入口由 ASA 受理目标并计算全局路径，再由路径适配器调用 Nav2 Controller Server 的 `FollowPath`。MPPI 使用实时雷达代价地图计算速度，速度桥以 10 Hz 转发给 RL。没有运行 Nav2 行为树、恢复行为服务器或全局自动重规划。

加载新地图时给出同一地图包的两个目录：

```bash
MAP="$M20_PROJECT_ROOT/map/runs/my_map"
ros2 launch m20_bringup navigation.launch.py execute_commands:=true \
  lightning_map:="$MAP/lightning" se2_map:="$MAP/se2"
```

## 2. 重新建图并保存

GPU 建图还需要 NVIDIA 驱动、CUDA Toolkit 12.6（含 nvcc、NPP 开发库和 NVTX3 头文件）及 VPI 3 开发文件。由用户在系统安装这些 NVIDIA 依赖，不提交显卡驱动、CUDA 环境或其他机器的安装目录。默认使用 `/usr/local/cuda-12.6` 和 `/opt/nvidia/vpi3`，也可导出 `M20_CUDA_ROOT`、`M20_VPI_ROOT`。若 NVTX3 头文件装在其他位置，可用 `M20_NVTX_INCLUDE` 指定包含 `nvtx3/` 的目录。编译架构由 GPU 自动查询，离线针对目标卡编译时可用 `M20_CUDA_ARCHITECTURES` 指定，例如 GTX 1650 是 `75`。

先完成第 1 节编译。然后在根目录：

```bash
bash scripts/install_deps.sh mapping
M20_BUILD_JOBS=2 bash scripts/build.sh mapping
source scripts/setup.bash mapping
export ROS_DOMAIN_ID=1
ros2 launch m20_bringup mapping.launch.py map_id:=my_map
```

建图时可开键盘。完成后保持建图节点运行，在另一个终端从同一工程根目录执行：

```bash
source scripts/setup.bash mapping
export ROS_DOMAIN_ID=1
ros2 run m20_mapping save_se2_mapping.py --map-id my_map
```

成功后得到 `map/runs/my_map/lightning/`（定位点云、分块和索引）、`map/runs/my_map/se2/`（`mesh.npz`、`field.npz`、`navmesh.json`）和清单。运行中的暂存位于隐藏的 `.my_map.work`，只有两套地图都完成后才发布完整地图目录，已有地图不会被覆盖。失败时不要删除暂存或覆盖旧图，先查看日志并以新 ID 重试。

## 3. 诊断

在已运行仿真/导航的另一个终端，加载相同环境和 ROS domain：

```bash
source scripts/setup.bash
export ROS_DOMAIN_ID=1
python3 tools/measure_m20_velocity.py --rate 10
# 或记录 MPPI 评分
python3 tools/record_mppi_scores.py --rate 5
```

评分使用工程内部的 MPPI 插件，不再需要独立 overlay。轨迹/评分仅在导航控制器实际计算时产生。运行输出放在 `outputs/`，本地建图结果默认不提交。

第三方原始授权声明保留在各源码目录。版本来源见 [UPSTREAM.md](UPSTREAM.md)。
