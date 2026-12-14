# M20 Gazebo 建图与导航 V1

Ubuntu 22.04 x86_64、ROS 2 Humble、Gazebo Classic 11。工程内包含 M20 模型、RL、Lightning-LM、nvblox、ASA、Nav2 MPPI 和 SCAN-Planner 的所需源码及一套演示地图。不需要克隆任何同级工作区。

| 目录 | 职责 |
| --- | --- |
| `description/` | URDF、Xacro、机器人网格、雷达与 IMU |
| `gazebo/` | 双层场景、简化碰撞模型、仿真传感器及机身过滤 |
| `control/` | ROS 2 Control、键盘、M20 SDK/RL 和 drdds |
| `slam/` | Lightning-LM、nvblox 和地图保存 |
| `nav/` | ASA、Nav2 MPPI、SCAN-Planner、路径适配与速度桥 |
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

默认加载 `map/demo/simple_building`，采用 Lightning 定位、ASA 全局路径和 MPPI 局部跟踪，不启动 nvblox。等全局规划器显示「就绪」，用 RViz 的 **Publish Point** 点击可通行地面。适配器接收完整路径，按平地、上楼或下楼分段执行。楼梯接口目前复用平地 MPPI 和 RL，只用于验证 Gazebo 里的分段调度，不代表能爬楼。导航运行时不要同时启用键盘速度发布。仅仿真可用 `ros2 launch m20_bringup simulation.launch.py`，然后在已配置的第二个终端运行 `ros2 run m20_control m20_keyboard_teleop`，按 `1` 站立，再按 `2` 进入 RL。

导航入口由 ASA 受理目标并计算全局路径，再由路径适配器调用 Nav2 Controller Server 的 `FollowPath`。MPPI 使用实时雷达代价地图计算速度，速度桥以 10 Hz 转发给 RL。没有运行 Nav2 行为树、恢复行为服务器或全局自动重规划。

### 使用 SCAN 做局部绕行和跟踪

默认仍是 MPPI。运行下列命令会启用 SCAN，不启动 Nav2 Controller Server，也不启动任何 Go2 仿真。沿用 M20 Gazebo、Lightning、ASA 和 RL。

```bash
# 在工程根目录运行
source scripts/setup.bash
export ROS_DOMAIN_ID=1
ros2 launch m20_bringup navigation.launch.py local_planner_backend:=scan execute_commands:=true
```

在 RViz 仍用 **Publish Point** 点地面。全局线来自 ASA，**局部候选轨迹（选中）**是 SCAN 的 B 样条，橙色的 **实时局部障碍点**来自 SCAN 的三维体素地图。SCAN 版不使用 MPPI 的二维代价地图。本版只执行平地路线，包含楼梯段的路线会拒绝执行，不代表已接好 M20 楼梯控制。完整话题链和源码来源见 [SCAN 接入说明](nav/scan_planner/INTEGRATION.md)。

### 重定位、状态和位姿查询（ROS 2）

导航启动后，在另一个终端调用。下面的初值接近演示地图起点，只适用于机器人确实在该位置附近时。
只测试接口时，可以用 `execute_commands:=false` 启动导航。

```bash
# 在工程根目录运行
source scripts/setup.bash
export ROS_DOMAIN_ID=1
ros2 service call /lightning/relocalize lightning/srv/Relocalize \
  '{pose: {header: {frame_id: map}, pose: {position: {x: -0.13, y: 0.06, z: 0.15}, orientation: {w: 1.0}}}}'
ros2 service call /lightning/get_localization_status lightning/srv/GetLocalizationStatus \
  '{request_id: 0}'
ros2 service call /lightning/get_pose lightning/srv/GetPose '{}'
```

重定位服务的 `accepted` 只表示提交成功。状态查询的 `request_id: 0` 表示最新一次，
也可以传入重定位返回的编号。`request_state` 的 `1` 表示等待匹配，`2` 表示本次初值重定位成功，
`3` 表示本次初值未匹配成功而是其他来源恢复了定位，`4` 表示旧请求已被替换。
`tracking_state` 和 `match_age_sec` 单独描述当前位置匹配的状态与新鲜度。
`/lightning/get_pose` 是手册 1.4.2 对应的内部服务，无需输入目标。仅在 `pose_valid: true`
时使用其 `map` 位姿和 RPY。`location` 的 `0` 表示可用，`1` 表示暂无有效定位。
`confidence` 按 `clamp((ndt_score - 1) / 2, 0, 1)` 映射，仅代表配准质量，
不代表正确概率。原 `get_localization_status` 的 `confidence` 仍是 NDT 原始分。

加载新地图时给出同一地图包的两个目录：

```bash
MAP="$M20_PROJECT_ROOT/map/runs/my_map"
ros2 launch m20_bringup navigation.launch.py execute_commands:=true \
  lightning_map:="$MAP/lightning" se2_map:="$MAP/se2"
```

### Gazebo 移动障碍物

导航启动后，另开一个终端运行橙色测试箱。下面让它在机器人前面横穿，仿真运行 20 秒后移除。

```bash
# 在工程根目录运行
source scripts/setup.bash
export ROS_DOMAIN_ID=1
ros2 run m20_gazebo moving_obstacle.py \
  --point 1.65 -1.10 --point 1.65 1.10 --speed 0.5 --visible-for 20
```

`--delay` 是出现前等待秒数，`--visible-for 0` 表示一直存在，按 `Ctrl+C` 移除。
`--speed 0` 可以只测静态停障。可指定多个 `--point X Y`，默认往返，也可用
`--mode once` 停在终点或 `--mode loop` 闭合循环。位置是 Gazebo `world` 坐标，
`--base-z` 设置箱底高度。速度和计时都用仿真时间，暂停时不推进。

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
