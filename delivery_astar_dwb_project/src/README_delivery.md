# 无人快递小车仿真说明

本项目在原有 `fishbot_description`、`fishbot_navigation2` 基础上新增了 `fishbot_delivery` 功能包，并新增了一张更大的快递小区地图。

## 功能流程

小车从快递驿站出发，依次前往 1号楼、2号楼、3号楼、4号楼取件点。每到一个点后，节点会向 `/delivery_notice` 发布“快递到了，请取件”的通知，然后等待取件确认。确认后自动前往下一个点，全部完成后返回快递驿站。

## 一键自动演示

```bash
cd ~/ros2_ws
colcon build
source install/setup.bash
ros2 launch fishbot_delivery delivery_sim.launch.py
```

默认自动演示模式下，每到一个取件点会等待 8 秒模拟用户取件，然后继续前往下一个点。

如果希望手动确认取件：

```bash
ros2 launch fishbot_delivery delivery_sim.launch.py auto_confirm_after:=0.0
```

每到一个点后，在另一个终端执行：

```bash
source ~/ros2_ws/install/setup.bash
ros2 topic pub --once /pickup_done std_msgs/msg/Bool "{data: true}"
```

或者运行终端确认节点：

```bash
ros2 run fishbot_delivery pickup_console
```

## 分步启动

终端1：启动 Gazebo 快递小区世界。

```bash
ros2 launch fishbot_description gazebo_delivery.launch.py
```

终端2：启动 Nav2。

```bash
ros2 launch fishbot_navigation2 navigation2.launch.py
```

终端3：发布初始位姿。

```bash
ros2 run fishbot_delivery initial_pose_publisher --ros-args -p use_sim_time:=true
```

终端4：启动配送任务。

```bash
ros2 launch fishbot_delivery delivery_task.launch.py auto_confirm_after:=8.0
```

## 主要话题

- `/delivery_notice`：给用户看的取件通知。
- `/delivery_state`：小车任务状态。
- `/pickup_done`：取件完成确认，类型为 `std_msgs/msg/Bool`。
- `/navigate_to_pose`：Nav2 导航动作接口。
- `/cmd_vel`：底盘速度指令。
- `/odom`：里程计。
- `/scan`：雷达数据。

## 修改配送点

配送点在：

```text
fishbot_delivery/config/delivery_points.yaml
```

只需要修改里面的 `x`、`y`、`yaw` 和 `message` 即可增加或减少配送点。
