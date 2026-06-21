# 无人快递小车稳定重构版

本版本默认使用 A* 全局规划 + DWB 局部规划 + 2D LaserScan 局部避障。3D 点云和动态障碍物保留为可选功能，默认关闭，先保证基础多点配送稳定运行。

## 编译

```bash
cd ~/delivery_astar_dwb_project_rebuild
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## 启动稳定版

```bash
ros2 launch fishbot_delivery astar_dwb_delivery_sim.launch.py enable_dynamic_obstacles:=false enable_3d_perception:=false
```

旧命令也保留：

```bash
ros2 launch fishbot_delivery rrt_3d_delivery_sim.launch.py enable_dynamic_obstacles:=false enable_3d_perception:=false
```

## 必查状态

```bash
ros2 lifecycle get /map_server
ros2 lifecycle get /amcl
ros2 lifecycle get /planner_server
ros2 lifecycle get /controller_server
ros2 run tf2_ros tf2_echo map base_footprint
```

这些都正常后，配送节点才会发送目标。

## 配送点说明

`src/fishbot_delivery/config/large_delivery_points.yaml` 中的过渡点已经校验为白色可通行区域：

- 过渡点1：(-14.0, -12.0)
- 过渡点2：(-10.0, -12.0)
- 过渡点3：(-8.0, -8.0)
- 1号楼取件点：(-7.70, 0.85)

不要把点放到紫色障碍物或粉色膨胀区里，否则 A* 会报 `failed to create plan`。
