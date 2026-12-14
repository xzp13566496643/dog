# M20 Gazebo 建图与导航 V1

本项目在 Gazebo 中集成 M20 模型、雷达与 IMU、建图定位、全局规划、局部避障和 RL 运动控制。运行环境为 **Ubuntu 22.04 x86_64、ROS 2 Humble、Gazebo Classic 11**。仓库包含所需的算法源码和一套双层场景演示地图，可直接加载演示地图验证导航，也可以重新建图并保存后再导航。

## 1. 系统框架与完整流程

### 1.1 建图与地图产物

Gazebo 提供激光点云和 IMU。传感器适配层过滤机器人自身回波，并将传感器数据送入 Lightning-LM。Lightning-LM 估计位姿并构建定位地图。nvblox 根据过滤后的点云和雷达位姿重建三角网格。保存工具将定位地图与基于网格生成的 ASA 通行地图打包到同一个地图目录。

```mermaid
flowchart TD
    sim["Gazebo M20 雷达与 IMU"] --> sensor["传感器适配与机身过滤"]
    sensor --> slam["Lightning-LM 建图与位姿估计"]
    slam --> locmap["lightning/ 定位地图"]
    sensor --> mesh["nvblox 三角网格重建"]
    slam -->|地图坐标系下的雷达位姿| mesh
    mesh --> asa_map["ASA 通行分析与搜索图构建"]
    asa_map --> se2map["se2/ 通行地图"]
    locmap --> bundle["同一地图包"]
    se2map --> bundle
```

| 地图产物 | 用途 |
| --- | --- |
| `lightning/` | 定位用的点云、分块和索引，供 Lightning-LM 匹配实时扫描。 |
| `se2/mesh.npz` | nvblox 重建的三角网格，作为通行分析的几何输入。 |
| `se2/field.npz` 和 `se2/navmesh.json` | ASA 的通行分析数据和全局规划图。 |
| `manifest.json` | 记录同一地图包中两类地图的目录。 |

### 1.2 定位、规划、跟踪与运动执行

1. **定位。** Lightning-LM 加载 `lightning/`，用实时雷达和 IMU 计算机器人在 `map` 下的位姿。位姿桥将其转换为导航节点使用的里程计。
2. **全局规划。** ASA 加载 `se2/`，根据当前位姿和目标点计算全局路线，并发布路径及地形分段信息。
3. **局部避障和跟踪。** 局部后端结合全局路线、实时雷达和位姿生成速度指令。启动时可选 MPPI 或 SCAN，两者共用上游定位、全局规划和下游运动接口。
4. **运动执行与反馈。** 速度桥以配置的 **10 Hz** 向 M20 RL 转发机身速度指令。RL 通过 ROS 2 Control 驱动 Gazebo 中的 M20。新的传感器数据与定位结果继续反馈给局部控制器。

```mermaid
flowchart TD
    saved["已保存的地图包"] --> loc["Lightning-LM 定位"]
    saved --> asa["ASA 全局规划"]
    goal["RViz 目标点或 ROS 2 目标位姿"] --> asa
    loc -->|当前位姿| asa
    asa -->|全局路线| local["局部规划与跟踪：MPPI 或 SCAN"]
    loc -->|位姿反馈| local
    sim["Gazebo M20"] -->|雷达与 IMU| loc
    sim -->|机身过滤后的雷达| local
    local --> bridge["速度桥 10 Hz"]
    bridge --> rl["M20 RL 与 ROS 2 Control"]
    rl --> sim
```

| 局部后端 | 规划与跟踪方式 | V1 运行范围 |
| --- | --- | --- |
| **Nav2 MPPI（默认）** | 路线适配器调用 Nav2 Controller Server 的 `FollowPath`，MPPI 结合实时二维代价地图计算速度。 | ASA 路线可按地形分段。楼梯段目前复用平地控制接口，用于验证分段调度。 |
| **SCAN-Planner** | 以实时点云更新三维占据体素地图，对碰撞区段用局部 A* 引导绕行，再优化 B 样条，由独立跟踪器基于实际位姿闭环输出速度。 | 平地路线。可查询 1.4.3 感知状态。 |

V1 的演示范围是 Gazebo 建图、定位和平地导航。楼梯运动控制、充电对桩、1.4.4 单点任务管理和 ASDU JSON/XML 协议适配留待后续。导航由 ASA 目标触发和局部跟踪组成，全局重规划由重新下发目标触发。

| 目录 | 职责 |
| --- | --- |
| [description/](description/) · [gazebo/](gazebo/) | 机器人模型、仿真场景、传感器和机身过滤 |
| [control/](control/) | ROS 2 Control、键盘、M20 SDK/RL |
| [slam/](slam/) | Lightning-LM、nvblox、地图保存 |
| [nav/](nav/) | ASA、MPPI、SCAN-Planner、路线和速度适配 |
| [bringup/](bringup/) | 仿真、建图、定位、导航启动入口 |
| [map/](map/) · [tools/](tools/) | 演示地图、建图结果与运行诊断工具 |

## 2. 操作流程与启动节点

以下命令从仓库根目录执行。所有参与同一仿真或导航会话的终端使用相同的 `ROS_DOMAIN_ID`。

### 2.1 安装与编译

先装好 ROS 2 Humble，并配置 Ubuntu 和 ROS 软件源，然后执行：

```bash
bash scripts/install_deps.sh nav
M20_BUILD_JOBS=2 bash scripts/build.sh nav
```

每个新终端先加载环境：

```bash
source scripts/setup.bash
export ROS_DOMAIN_ID=1
```

### 2.2 使用演示地图导航

默认读取 `map/demo/simple_building`。分别用以下命令选择 MPPI 或 SCAN，每次启动一种后端。

```bash
# MPPI
ros2 launch m20_bringup navigation.launch.py execute_commands:=true
```

```bash
# SCAN
ros2 launch m20_bringup navigation.launch.py \
  local_planner_backend:=scan execute_commands:=true
```

等全局规划器显示「就绪」，在 RViz 用 **Publish Point** 点击可通行地面。使用 SCAN 时，可同时查看 ASA 全局路径、**局部候选轨迹（选中）**及**实时局部障碍点**。仅测试规划和查询服务时，设 `execute_commands:=false`。运行自动导航时请先退出键盘控制。SCAN 的话题链和源码接入说明见 [SCAN 接入说明](nav/scan_planner/INTEGRATION.md)。

已有自建地图时，从**同一个地图包**指定两类目录：

```bash
MAP="$M20_PROJECT_ROOT/map/runs/my_map"
ros2 launch m20_bringup navigation.launch.py execute_commands:=true \
  lightning_map:="$MAP/lightning" se2_map:="$MAP/se2"
```

### 2.3 仅启动仿真或定位

```bash
# 仅启动 Gazebo 和机器人
ros2 launch m20_bringup simulation.launch.py

# 或在演示地图上启动定位
ros2 launch m20_bringup localization.launch.py
```

需要键盘控制时，另开一个加载了相同 ROS 环境的终端，运行 `ros2 run m20_control m20_keyboard_teleop`。按 `1` 请求站立，按 `2` 进入 RL 控制。

### 2.4 重新建图与保存

GPU 建图需要 NVIDIA 驱动、CUDA Toolkit 12.6（含 nvcc、NPP 开发文件）和 VPI 3 开发文件。默认路径是 `/usr/local/cuda-12.6` 和 `/opt/nvidia/vpi3`，可通过 `M20_CUDA_ROOT`、`M20_VPI_ROOT` 指定。若 NVTX3 头文件位于其他目录，可设置 `M20_NVTX_INCLUDE` 为包含 `nvtx3/` 的目录。编译架构默认自动查询，也可用 `M20_CUDA_ARCHITECTURES` 指定，GTX 1650 对应 `75`。

完成第 2.1 节的编译后，启动建图：

```bash
bash scripts/install_deps.sh mapping
M20_BUILD_JOBS=2 bash scripts/build.sh mapping
source scripts/setup.bash mapping
export ROS_DOMAIN_ID=1
ros2 launch m20_bringup mapping.launch.py map_id:=my_map
```

建图时可用键盘控制。完成后保持建图节点运行，在另一个终端保存，并使用**与启动时相同的地图 ID**：

```bash
source scripts/setup.bash mapping
export ROS_DOMAIN_ID=1
ros2 run m20_mapping save_se2_mapping.py --map-id my_map
```

运行时数据暂存在 `map/runs/.my_map.work`。两类地图都保存成功后，完整地图包会出现在 `map/runs/my_map/`，可以按第 2.2 节加载。已有地图保留。若保存失败，保留暂存目录和日志，检查原因后用新的地图 ID 重试。

### 2.5 主要节点与话题

| 节点或模块 | 主要数据接口 |
| --- | --- |
| Gazebo 传感器适配 | 为 Lightning 提供 `/LIDAR/POINTS`、`/IMU`，并提供过滤后的雷达话题 `/sim/front_lidar/points_filtered`。 |
| Lightning-LM、位姿桥 | 定位输出 `/lightning/pose`，位姿桥发布导航里程计 `/nvblox_lio/odom`。 |
| ASA 全局规划 | RViz 点选使用 `/clicked_point`，程序目标使用 `/se2_global/goal_pose`（`PoseStamped`），输出路线 `/se2_global/navigation_route` 和状态 `/se2_global/status`。 |
| SCAN / MPPI | SCAN 发布 `/m20_scan/planning/bspline`，MPPI 由 Nav2 `FollowPath` 执行。局部执行状态可看 `/m20_nav/local_status`。 |
| 速度桥 | 输入 `/se2_scan/cmd_vel_stamped`，启用 `execute_commands` 时将速度发到 `/rl_deploy/cmd_vel`。 |

## 3. ROS 2 服务

导航启动后，在加载了相同环境的另一个终端调用。以下是 V1 对应 M20 Pro 巡检手册的内部 ROS 2 服务。

| 对应功能 | 服务 | 请求与响应 |
| --- | --- | --- |
| **1.4.1 初始化和重置定位** | `/lightning/relocalize`（`lightning/srv/Relocalize`） | 输入 `map` 下的初始位姿（XYZ、四元数）。返回受理结果和 `request_id`，匹配结果由下方的辅助服务查询。 |
| **重定位结果查询（辅助）** | `/lightning/get_localization_status`（`lightning/srv/GetLocalizationStatus`） | 输入 `request_id`，填 `0` 查最新一次。返回请求结果、跟踪状态、匹配新鲜度及 NDT 原始分。 |
| **1.4.2 获取地图坐标系下的位置信息** | `/lightning/get_pose`（`lightning/srv/GetPose`） | 空请求。返回 `map` 下的位姿、有效标志、定位状态、0～1 置信度和 NDT 原始分。 |
| **1.4.3 获取导航中的感知软件状态信息** | `/m20_nav/get_perception_status`（`scan_planner_msgs/srv/GetPerceptionStatus`） | 空请求。SCAN 后端下可用，只返回 `location`（0 正常，1 丢失或不可用）和 `obs_state`（0 未避障，1 绕行或障碍停车）。 |

以下初值接近演示地图起点，适用于机器人确实在该位置附近时：

```bash
ros2 service call /lightning/relocalize lightning/srv/Relocalize \
  '{pose: {header: {frame_id: map}, pose: {position: {x: -0.13, y: 0.06, z: 0.15}, orientation: {w: 1.0}}}}'

ros2 service call /lightning/get_localization_status lightning/srv/GetLocalizationStatus \
  '{request_id: 0}'

ros2 service call /lightning/get_pose lightning/srv/GetPose '{}'

# 使用 SCAN 后端时
ros2 service call /m20_nav/get_perception_status scan_planner_msgs/srv/GetPerceptionStatus '{}'
```

重定位的 `accepted=true` 表示已受理。查询指定请求时，`request_state=1` 表示待处理，`2` 表示本次重定位成功，`3` 表示本次请求失败，`4` 表示已被新请求替换。读取地图位姿前检查 `pose_valid=true`。`get_pose` 的置信度按 `clamp((ndt_score - 1) / 2, 0, 1)` 映射，用于表示配准质量。

## 4. 仿真测试与诊断

### 4.1 移动障碍物测试

仿真启动后，在另一个终端运行测试箱。下面让箱子横穿场景，在 **20 秒仿真时间**后移除：

```bash
ros2 run m20_gazebo moving_obstacle.py \
  --point 1.65 -1.10 --point 1.65 1.10 --speed 0.5 --visible-for 20
```

位置使用 Gazebo 的 `world` 坐标。多个 `--point X Y` 默认往返，`--mode once` 到终点后停留，`--mode loop` 闭合循环。`--speed 0` 用于静态停障测试，`--visible-for 0` 保留到按 `Ctrl+C`。`--delay` 设置出现前等待时间，`--base-z` 设置箱底高度。

### 4.2 测速与 MPPI 评分

```bash
python3 tools/measure_m20_velocity.py --rate 10

# 使用 MPPI 后端时，记录局部轨迹评分
python3 tools/record_mppi_scores.py --rate 5
```

MPPI 评分在控制器计算时产生。测试输出放在 `outputs/`，自建地图位于 `map/runs/`，两处均作为本地运行数据管理。

第三方授权声明保留在各源码目录。源码来源与版本见 [UPSTREAM.md](UPSTREAM.md)。
