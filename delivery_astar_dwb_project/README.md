# 无人快递小车 — 多规划算法导航系统

基于 ROS2 Humble + Nav2 + Gazebo 的无人快递配送机器人。默认使用 **A\* 全局规划 + DWB 局部规划**，同时内置 **RRT、RRT\*、MPPI、RRT-Local** 等多种可选规划器，配合多层安全制动、动态障碍物管理、代价地图残影清理、仿真定位补偿等鲁棒性增强模块。

---

## 系统架构

```
┌─────────────────────────────────────────────────────┐
│                  Delivery Manager                    │
│         (多点配送任务编排 + 自动取件确认)              │
└──────────────────────┬──────────────────────────────┘
                       │ NavigateToPose Action
┌──────────────────────▼──────────────────────────────┐
│                  Nav2 BT Navigator                    │
│  ┌──────────────┐  ┌──────────────┐  ┌────────────┐ │
│  │ PlannerServer│  │ControllerSvr │  │  Smoother   │ │
│  │  A*/RRT/RRT* │  │ DWB/MPPI/RRT │  │   Server    │ │
│  └──────────────┘  └──────────────┘  └────────────┘ │
└──────────────────────┬──────────────────────────────┘
                       │ /cmd_vel
┌──────────────────────▼──────────────────────────────┐
│               Collision Guard (安全制动)              │
│     三段扇形雷达检测 + TTC + 原地旋转脱困             │
└──────────────────────┬──────────────────────────────┘
                       │ /cmd_vel_safe
┌──────────────────────▼──────────────────────────────┐
│             Velocity Smoother → DiffDrive            │
└─────────────────────────────────────────────────────┘
```

---

## 功能创新点

### 1. 多规划器可插拔架构
| 规划器 | 层 | 类型 | 特点 |
|--------|-----|------|------|
| **A\* (Navfn)** | 全局 | 图搜索 | 基于 Dijkstra/A* 的全局最优路径 |
| **RRT** | 全局 | 采样 | 快速探索随机树，适合高维空间 |
| **RRT\*** | 全局 | 采样 | 渐进最优 RRT，带重连优化 |
| **DWB** | 局部 | 轨迹评分 | 动态窗口法，多目标轨迹评估 |
| **MPPI** | 局部 | 采样MPC | 模型预测路径积分控制 |
| **RRT-Local** | 局部 | 采样 | 自定义 RRT 局部控制器 |

通过配置文件切换规划器，无需修改代码。

### 2. 安全制动层 (CollisionGuard)
- **三段扇形雷达检测**：紧急区(14°)、停止区(24°)、减速区(38°)
- **TTC（碰撞时间）计算**：基于相对距离和速度的动态制动
- **原地旋转脱困**：检测连续原地旋转 > 5 秒 → 短距离后退 → 交 Nav2 重规划
- **保留转向能力**：制动时允许角速度，避免 DWB 被锁死
- 位于 `/cmd_vel` 和机器人驱动之间，作为最后一道安全防线

### 3. 雷达时序动态残影清理 (CostmapFastClearer)
- **不依赖 Gazebo 模型名称**，纯雷达时序判断
- 72 扇区跟踪：记录障碍物"出现→停留→消失"的时空模式
- 仅在车辆低速 + 低角速度时学习（避免原地旋转误判墙体）
- 前方被真实障碍物阻挡时永不清理（避免误擦新插入的静态障碍物）
- 冷却机制防止高频清理

### 4. 鲁棒动态障碍物管理
- 通过 `/model_states` 实时确认实体存在后才移动
- 实体被手动删除后自动重新生成（不疯狂刷日志）
- 启动时不异步删除旧模型（避免误删新 Spawn 的实体）
- 动态障碍物接近机器人时暂停移动，避免物理碰撞

### 5. 仿真定位补偿
- 比较 Gazebo 真值位姿与 AMCL/TF 估计位姿
- 需 **连续多次** 偏差超阈值才发布 `/initialpose`（避免频繁重定位）
- 补偿时先停车、清代价地图、重复发布初始位姿确保 AMCL 接收

### 6. 多点配送任务编排
- YAML 配置文件定义配送点和快递驿站
- 支持取件点（need_pickup）和过渡点自动区分
- 自动取件确认（可配置等待时间）
- 导航失败暂停当前点，不误跳到下一个点
- 全部完成后自动返回驿站

---

## 多规划算法详解

### A\* 全局规划 (NavfnPlanner)
基于栅格地图的图搜索算法，使用启发式函数 `f(n) = g(n) + h(n)` 引导搜索方向。Nav2 内置的 Navfn 支持 Dijkstra 和 A* 两种模式。

**配置** (`src/fishbot_navigation2/config/nav2_params.yaml`):
```yaml
planner_server:
  ros__parameters:
    GridBased:
      plugin: "nav2_navfn_planner/NavfnPlanner"
      use_astar: false        # false=Dijkstra, true=A*
      tolerance: 0.5
      allow_unknown: true
```

### RRT 全局规划 (自研 C++)
快速探索随机树（Rapidly-exploring Random Tree），通过随机采样+最近节点+步长扩展构建搜索树。

**核心算法** (`src/fishbot_rrt_planner/include/fishbot_rrt_planner/rrt_global_planner.hpp`):
```
1. 初始化树，根节点为起点
2. 循环直到超限或到达目标：
   a. 以 goal_bias 概率采样目标点，否则随机采样
   b. 在树中找最近节点 nearest
   c. 从 nearest 朝采样点扩展 step_size 得到新节点
   d. 检查新节点和连线是否碰撞
   e. 若安全，加入树中
3. 回溯构建路径并平滑
```

- 参数：`step_size=0.35m, goal_bias=0.15, max_iterations=6000`
- 支持地形代价格网融合（traversability grid）

### RRT\* 全局规划 (自研 C++，Nav2 插件)
RRT 的渐进最优变体，通过 **ChooseParent** 和 **Rewire** 操作不断优化路径。

**核心算法** (`src/fishbot_rrt_star_planner_nav2_migrated/fishbot_rrt_star_planner/include/fishbot_rrt_star_planner/rrt_star.hpp`):
```
1. 初始化树
2. 循环直到目标到达或超限：
   a. sampleFree() — 采样自由空间点
   b. getNearestNodeId() — 找最近节点
   c. steer() — 朝采样点扩展 ε 步长
   d. chooseParent() — 在半径 r 内找最优父节点（最小代价）
   e. rewire() — 用新节点重连半径内其他节点
   f. isGoalReached() — 检测目标可达
3. computeFinalPath() — 回溯最优路径
```

- 参数：`epsilon=0.25, radius=1.0, max_num_nodes=5000, goal_sample_rate=0.08`
- 完整实现：碰撞检测器、随机数生成器、节点管理分离

### DWB 局部规划 (Nav2)
动态窗口法（Dynamic Window Approach）的改进版 — DWB。在速度空间采样轨迹，用多个 Critic 评分：
- **GoalDist**: 距离目标距离
- **PathDist**: 偏离全局路径距离
- **GoalAlign**: 目标朝向对齐
- **PathAlign**: 路径朝向对齐
- **ObstacleFootprint**: 障碍物避碰
- **RotateToGoal**: 旋转对准目标
- **BaseObstacle**: 基础避障

### MPPI 局部规划 (Nav2 可选)
模型预测路径积分（Model Predictive Path Integral）控制，基于采样的随机最优控制方法：
- `batch_size=1200` 条采样轨迹
- `time_steps=48` 个预测步
- 使用温度参数控制探索/利用平衡
- 多 Critic 加权优化

### RRT 局部控制器 (自研 C++)
自定义的 RRT 局部规划器，在局部代价地图中运行 RRT 算法生成即时轨迹：
- 前视距离 `lookahead_dist=1.5m`
- 短时积分 `rollout_time=0.8s`
- 支持差速运动模型传播
- 作为 Nav2 Controller 插件运行

---

## 编译与运行

### 环境要求
- Ubuntu 22.04
- ROS2 Humble
- Gazebo Fortress (Ignition)
- Nav2

### 编译
```bash
cd delivery_astar_dwb_project
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

### 启动（稳定版）
```bash
# A* + DWB 默认，关闭动态障碍物和3D感知
ros2 launch fishbot_delivery astar_dwb_delivery_sim.launch.py \
  enable_dynamic_obstacles:=false \
  enable_3d_perception:=false

# RRT* + MPPI 组合
ros2 launch fishbot_delivery rrt_3d_delivery_sim.launch.py
```

### 关键检查
```bash
ros2 lifecycle get /map_server
ros2 lifecycle get /amcl
ros2 lifecycle get /planner_server
ros2 lifecycle get /controller_server
ros2 run tf2_ros tf2_echo map base_footprint
```

---

## 项目结构
```
delivery_astar_dwb_project/
├── src/
│   ├── fishbot_delivery/          # 配送管理、安全制动、障碍物管理
│   ├── fishbot_description/       # URDF 模型、Gazebo world
│   ├── fishbot_navigation2/       # Nav2 配置（A*/DWB / RRT*/MPPI）
│   ├── fishbot_perception_3d/     # 3D 点云 + 可通行性格网（可选）
│   ├── fishbot_rrt_planner/       # 自研 RRT 全局+局部规划器 (C++)
│   └── fishbot_rrt_star_planner_nav2_migrated/  # 自研 RRT* Nav2 插件 (C++)
├── README.md
├── README_FIX5_NOTES.md           # fix5 修改说明
└── README_STABLE_REBUILD.md       # 稳定重构说明
```

---

## Fix5 核心修复
1. 动态障碍物管理器启动时不再异步删除旧模型
2. Gazebo 中动态障碍物被手动删除后自动重生成
3. 代价地图残影清理仅在低速+低角速度时学习
4. 安全制动增加原地旋转脱困
5. 仿真定位补偿需连续多次偏差超阈值才重定位
