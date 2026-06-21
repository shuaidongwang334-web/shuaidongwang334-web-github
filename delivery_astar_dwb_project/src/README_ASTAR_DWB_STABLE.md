# 无人快递小车稳定版代码说明

本版本基于原来的 3D LiDAR / 大地图 / 多点快递配送工程整理。为了保证仿真先稳定跑通，导航配置已切换为：

- 全局规划：Nav2 NavfnPlanner，`use_astar: true`，即 A* 全局路径规划。
- 局部规划：DWBLocalPlanner。
- 感知：保留 3D LiDAR 点云处理，`/points_raw -> /points_filtered -> /points_obstacles`。
- 局部代价地图：使用 VoxelLayer 接收 `/points_obstacles`，用于局部避障。
- 全局代价地图：只使用静态地图和膨胀层，避免点云误影响全局规划。
- 动态障碍物：默认关闭，跑通后可通过 `enable_dynamic_obstacles:=true` 开启。

## 编译

```bash
cd ~/delivery_astar_dwb_project
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## 启动稳定版

```bash
ros2 launch fishbot_delivery rrt_3d_delivery_sim.launch.py
```

虽然 launch 文件名仍然包含 `rrt_3d`，但本版本实际加载的是 A* + DWB。

## 启动动态障碍物测试

```bash
ros2 launch fishbot_delivery rrt_3d_delivery_sim.launch.py enable_dynamic_obstacles:=true
```

## 启动后检查

```bash
ros2 param get /planner_server GridBased.plugin
ros2 param get /planner_server GridBased.use_astar
ros2 param get /controller_server FollowPath.plugin
ros2 topic echo /cmd_vel
```

正常应显示：

```text
nav2_navfn_planner/NavfnPlanner
true
dwb_core::DWBLocalPlanner
```

## 后续替换 GitHub RRT 插件

以后只需要修改 `fishbot_navigation2/config/nav2_params_rrt_3d.yaml` 中的 `planner_server` 部分，把 `GridBased.plugin` 从 `nav2_navfn_planner/NavfnPlanner` 改成 GitHub 插件的类型名即可。建议局部规划器继续保留 DWB。
