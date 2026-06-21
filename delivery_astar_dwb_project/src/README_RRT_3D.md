# 无人快递小车仿真：3D LiDAR + RRT 全局规划 + RRT 局部规划

本项目基于原 fishbot 无人快递小车继续扩展，新增两个核心功能包：

- `fishbot_rrt_planner`：Nav2 插件包，包含 RRT 全局规划器和 RRT 局部控制器。
- `fishbot_perception_3d`：3D LiDAR 点云处理包，包含点云滤波、障碍物点云提取、可通行栅格发布。

## 推荐放置路径

不要放在中文路径下，建议：

```bash
mkdir -p ~/delivery_ws/src
cd ~/delivery_ws/src
unzip delivery_rrt3d_project.zip
```

如果解压后外面多了一层目录，就把里面的包移动到 `src` 下，最终结构应为：

```text
~/delivery_ws/src
├── fishbot_description
├── fishbot_navigation2
├── fishbot_delivery
├── fishbot_perception_3d
└── fishbot_rrt_planner
```

## 编译

```bash
cd ~/delivery_ws
source /opt/ros/humble/setup.bash
rosdep install --from-paths src -y --ignore-src
colcon build --symlink-install
source install/setup.bash
```

## 启动 RRT + 3D LiDAR 版本

```bash
ros2 launch fishbot_delivery rrt_3d_delivery_sim.launch.py
```

关闭动态障碍物：

```bash
ros2 launch fishbot_delivery rrt_3d_delivery_sim.launch.py enable_dynamic_obstacles:=false
```

手动确认取件：

```bash
ros2 launch fishbot_delivery rrt_3d_delivery_sim.launch.py auto_confirm_after:=0.0
```

另开终端：

```bash
cd ~/delivery_ws
source install/setup.bash
ros2 run fishbot_delivery pickup_console
```

## 关键话题

```text
/points_raw           Gazebo 3D LiDAR 原始点云
/points_filtered      滤波后的点云
/points_obstacles     送入 Nav2 VoxelLayer 的障碍物点云
/traversability_grid  简化 2.5D 可通行代价栅格
/scan                 AMCL 使用的 2D 雷达
/cmd_vel              Nav2/RRTLocalController 输出速度
/delivery_notice      到点取件通知
/pickup_done          取件完成确认
```

## 核心文件

```text
fishbot_description/urdf/fishbot/sensor/lidar3d.urdf.xacro
fishbot_description/urdf/fishbot/plugins/gazebo_sensor_plugin.xacro
fishbot_navigation2/config/nav2_params_rrt_3d.yaml
fishbot_delivery/launch/rrt_3d_delivery_sim.launch.py
fishbot_perception_3d/fishbot_perception_3d/pointcloud_filter_node.py
fishbot_perception_3d/fishbot_perception_3d/traversability_grid_node.py
fishbot_rrt_planner/src/rrt_global_planner.cpp
fishbot_rrt_planner/src/rrt_local_controller.cpp
```

## 设计说明

3D LiDAR 负责获取点云；`fishbot_perception_3d` 对点云做过滤并提取障碍物点；Nav2 的 VoxelLayer 使用 `/points_obstacles` 生成局部 3D 障碍代价；RRT 全局规划器在全局代价地图中采样搜索路径；RRT 局部控制器在局部代价地图中生成短距离可行轨迹，并通过简化 pure-pursuit 输出 `/cmd_vel`。

注意：这是仿真与课程设计级完整框架。真实机器人要进一步加入 IMU+编码器融合、3D 点云到 map/odom 的严格 TF 变换、地面分割、坡度估计和底盘闭环控制。
