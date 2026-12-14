# SCAN-Planner 接入 M20

本目录包含 SCAN-Planner 的规划器、占据体素、A*、样条、跟踪和 ROS 2 消息源码。
源自 [ros2-community d0b921c](https://github.com/wuyi2121/SCAN-Planner/tree/d0b921c9b05a6d291d144d60882b2e0e88d2c0e0)，
原 Apache-2.0 LICENSE 和 NOTICE 随代码保留。M20 不使用上游 Go2 演示运行入口或模型。

在工程根目录使用 `bash scripts/build.sh nav` 构建。
`ros2 launch m20_bringup navigation.launch.py local_planner_backend:=scan execute_commands:=true`
选择 SCAN。改成 `mppi` 可以用原版，不会同时运行两套控制器。

| 输入或输出 | 处理方式 |
| --- | --- |
| `/se2_global/navigation_route` | ASA 地图坐标路线，M20 适配器检查地形，去掉原地转向重复点，转换为 `/m20_scan/initial_path` |
| `/sim/front_lidar/points_filtered` | Gazebo 自身过滤后的 PointCloud2，按扫描时间用 TF 转到地图坐标，并保留雷达原点进行射线融合 |
| `/nvblox_lio/odom` | 既有桥从 Lightning 位姿生成的机身里程计，名字是历史接口，并未增加 nvblox |
| `/m20_scan/planning/bspline` | SCAN 生成的带时间局部轨迹 |
| `/m20_nav/local_path`、`/m20_nav/local_obstacles` | RViz 用的采样样条和实际占据体素 |
| `/se2_scan/cmd_vel_stamped` | 通过路线标识、新鲜度检查的 SCAN 机身指令。共用速度桥在启用 `execute_commands` 时转发到 `/rl_deploy/cmd_vel` |
| `/m20_nav/local_status` | SCAN 接收路线和执行状态 |

原地航向目标、含楼梯的路线暂不执行。ASA 输出的是地面高度，SCAN 计算时
加 `grid_map.body_height` 得到机身高度。M20 的调参在
`nav/m20_nav/config/scan_sim.yaml`，速度限幅是仿真初始值。

路线取消、非法路线和过期输入会停发旧路线速度。SCAN 不自动改 ASA 的全局路线。
