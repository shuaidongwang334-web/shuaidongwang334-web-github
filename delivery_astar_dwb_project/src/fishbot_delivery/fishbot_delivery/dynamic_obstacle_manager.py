#!/usr/bin/env python3
import math
import os
from dataclasses import dataclass
from typing import List, Tuple

import yaml

import rclpy
from rclpy.node import Node

from gazebo_msgs.srv import SpawnEntity, DeleteEntity, SetEntityState
from gazebo_msgs.msg import EntityState, ModelStates
from geometry_msgs.msg import Pose


def parse_bool(value, default=False):
    if value is None:
        return default
    if isinstance(value, bool):
        return value
    if isinstance(value, (int, float)):
        return bool(value)
    return str(value).strip().lower() in ('1', 'true', 'yes', 'y', 'on', '是', '开启')


@dataclass
class MovingObstacle:
    name: str
    obs_type: str
    size: Tuple[float, float, float]
    radius: float
    height: float
    speed: float
    loop: bool
    path: List[Tuple[float, float]]
    color: Tuple[float, float, float, float]

    @property
    def z(self) -> float:
        if self.obs_type == 'cylinder':
            return self.height * 0.5
        return self.size[2] * 0.5


class DynamicObstacleManager(Node):
    """Robust Gazebo dynamic obstacle manager.

    Important fixes:
    - Uses /model_states by default because libgazebo_ros_state.so publishes there.
    - Does not call /set_entity_state until Gazebo confirms the entity exists.
    - Retries spawn if Gazebo does not confirm the entity.
    - Pauses obstacles before physically pushing the robot in Gazebo.
    """

    def __init__(self):
        super().__init__('dynamic_obstacle_manager')

        self.declare_parameter('enabled', False)
        self.declare_parameter('scene_file', '')
        self.declare_parameter('update_rate', 12.0)
        self.declare_parameter('service_wait_timeout', 60.0)
        self.declare_parameter('model_states_topic', '/model_states')
        self.declare_parameter('avoid_robot_collision', True)
        self.declare_parameter('robot_entity', 'fishbot')
        self.declare_parameter('robot_safety_radius', 1.05)
        self.declare_parameter('spawn_retry_interval', 2.0)
        self.declare_parameter('spawn_confirm_timeout', 8.0)
        self.declare_parameter('cleanup_existing', False)

        self.enabled = parse_bool(self.get_parameter('enabled').value, default=False)
        self.scene_file = str(self.get_parameter('scene_file').value)
        self.update_rate = max(float(self.get_parameter('update_rate').value), 1.0)
        self.service_wait_timeout = max(float(self.get_parameter('service_wait_timeout').value), 5.0)
        self.model_states_topic = str(self.get_parameter('model_states_topic').value)
        self.avoid_robot_collision = parse_bool(self.get_parameter('avoid_robot_collision').value, default=True)
        self.robot_entity = str(self.get_parameter('robot_entity').value)
        self.robot_safety_radius = float(self.get_parameter('robot_safety_radius').value)
        self.spawn_retry_interval = max(float(self.get_parameter('spawn_retry_interval').value), 0.5)
        self.spawn_confirm_timeout = max(float(self.get_parameter('spawn_confirm_timeout').value), 2.0)
        self.cleanup_existing = parse_bool(self.get_parameter('cleanup_existing').value, default=False)
        self.missing_warned = set()

        self.robot_xy = None
        self.gazebo_entities = set()
        self.spawn_requested_time = {}
        self.spawned_names = set()
        self.spawn_pending = set()
        self.current_positions = {}
        self.start_time = None
        self.move_started_logged = False

        if not self.enabled:
            self.get_logger().info('动态障碍物已关闭。')
            return

        self.obstacles = self.load_obstacles(self.scene_file)
        if not self.obstacles:
            self.get_logger().error('没有可用的动态障碍物配置，节点退出。')
            return

        self.spawn_client = self.create_client(SpawnEntity, '/spawn_entity')
        self.delete_client = self.create_client(DeleteEntity, '/delete_entity')
        self.set_state_client = self.create_client(SetEntityState, '/set_entity_state')
        self.create_subscription(ModelStates, self.model_states_topic, self.on_model_states, 10)

        self.get_logger().info('正在等待 Gazebo 服务：/spawn_entity、/delete_entity、/set_entity_state ...')
        spawn_ok = self.wait_for_client(self.spawn_client, '/spawn_entity')
        delete_ok = self.wait_for_client(self.delete_client, '/delete_entity')
        state_ok = self.wait_for_client(self.set_state_client, '/set_entity_state')

        if not spawn_ok:
            self.get_logger().error('等待 /spawn_entity 超时，动态障碍物无法生成。')
            return
        if not delete_ok:
            self.get_logger().warn('等待 /delete_entity 超时，将跳过启动前删除旧模型。')
        if not state_ok:
            self.get_logger().error('等待 /set_entity_state 超时，障碍物可生成但无法移动。请确认 world 中已加载 libgazebo_ros_state.so。')

        self.state_service_ready = state_ok
        if self.cleanup_existing:
            self.delete_old_obstacles()
        else:
            self.get_logger().info('启动时不主动删除旧动态障碍物；若模型已存在则直接复用，避免异步删除把新生成模型删掉。')

        self.spawn_timer = self.create_timer(self.spawn_retry_interval, self.ensure_spawned)
        if self.state_service_ready:
            self.update_timer = self.create_timer(1.0 / self.update_rate, self.update_obstacles)

        self.get_logger().info(
            f'动态障碍物节点已启动：数量={len(self.obstacles)}，更新频率={self.update_rate:.1f} Hz，'
            f'model_states={self.model_states_topic}，防撞保护={self.avoid_robot_collision}。'
        )

    def on_model_states(self, msg: ModelStates):
        self.gazebo_entities = set(msg.name)

        # If a dynamic obstacle was manually deleted or accidentally removed by
        # Gazebo, do not keep sending SetEntityState to a non-existing model.
        # Remove it from spawned_names and let ensure_spawned() recreate it.
        for name in list(self.spawned_names):
            if name not in self.gazebo_entities:
                self.spawned_names.discard(name)
                self.spawn_pending.discard(name)
                self.current_positions.pop(name, None)
                self.start_time = None
                if name not in self.missing_warned:
                    self.get_logger().warn(f'检测到动态障碍物 {name} 已从 Gazebo 消失，将停止移动并重新生成。')
                    self.missing_warned.add(name)

        for obs in self.obstacles:
            if obs.name in self.gazebo_entities:
                if obs.name not in self.spawned_names:
                    self.get_logger().info(f'Gazebo 已确认动态障碍物存在：{obs.name}')
                self.spawned_names.add(obs.name)
                self.spawn_pending.discard(obs.name)
                self.missing_warned.discard(obs.name)

        if self.avoid_robot_collision:
            try:
                idx = msg.name.index(self.robot_entity)
                pose = msg.pose[idx]
                self.robot_xy = (float(pose.position.x), float(pose.position.y))
            except ValueError:
                pass

    def wait_for_client(self, client, name: str) -> bool:
        waited = 0.0
        while rclpy.ok() and waited < self.service_wait_timeout:
            if client.wait_for_service(timeout_sec=1.0):
                self.get_logger().info(f'Gazebo 服务已就绪：{name}')
                return True
            waited += 1.0
            self.get_logger().info(f'等待 {name} ... {waited:.0f}/{self.service_wait_timeout:.0f}s')
        return False

    def load_obstacles(self, scene_file: str) -> List[MovingObstacle]:
        data = {}
        if scene_file and os.path.exists(scene_file):
            with open(scene_file, 'r', encoding='utf-8') as f:
                data = yaml.safe_load(f) or {}
            self.get_logger().info(f'已读取动态障碍物配置：{scene_file}')
        else:
            self.get_logger().warn(f'未找到 scene_file：{scene_file}，使用内置默认动态障碍物。')

        raw_list = data.get('dynamic_obstacles') or self.default_obstacles()
        result = []
        colors = [
            (0.95, 0.10, 0.10, 1.0),
            (1.00, 0.55, 0.05, 1.0),
            (0.10, 0.35, 1.00, 1.0),
            (0.60, 0.10, 0.90, 1.0),
        ]
        for i, item in enumerate(raw_list):
            try:
                name = str(item.get('name', f'moving_obstacle_{i+1}'))
                obs_type = str(item.get('type', 'box')).lower()
                speed = max(float(item.get('speed', 0.4)), 0.05)
                loop = parse_bool(item.get('loop', True), default=True)
                path = item.get('path', [])
                if len(path) < 2:
                    self.get_logger().warn(f'{name} 的 path 少于两个点，已跳过。')
                    continue
                path_xy = [(float(p[0]), float(p[1])) for p in path]
                if obs_type == 'cylinder':
                    radius = float(item.get('radius', 0.28))
                    height = float(item.get('height', 1.2))
                    size = (radius * 2.0, radius * 2.0, height)
                else:
                    obs_type = 'box'
                    s = item.get('size', [0.6, 0.45, 0.8])
                    size = (float(s[0]), float(s[1]), float(s[2]))
                    radius = 0.0
                    height = size[2]
                result.append(MovingObstacle(name, obs_type, size, radius, height, speed, loop, path_xy, colors[i % len(colors)]))
            except Exception as exc:
                self.get_logger().warn(f'动态障碍物配置解析失败，已跳过：{item}，原因：{exc}')
        return result

    def default_obstacles(self):
        return [
            {'name': 'moving_person_1', 'type': 'cylinder', 'radius': 0.28, 'height': 1.4, 'speed': 0.70, 'loop': True, 'path': [[-11.0, 6.0], [3.0, 6.0]]},
            {'name': 'moving_cart_1', 'type': 'box', 'size': [0.80, 0.50, 0.80], 'speed': 0.55, 'loop': True, 'path': [[-18.0, -4.0], [-5.0, -4.0]]},
            {'name': 'moving_person_2', 'type': 'cylinder', 'radius': 0.28, 'height': 1.4, 'speed': 0.65, 'loop': True, 'path': [[9.0, -12.0], [18.0, -12.0]]},
        ]

    def delete_old_obstacles(self):
        if not self.delete_client.service_is_ready():
            return
        for obs in self.obstacles:
            req = DeleteEntity.Request()
            req.name = obs.name
            self.delete_client.call_async(req)

    def make_box_sdf(self, obs: MovingObstacle) -> str:
        sx, sy, sz = obs.size
        r, g, b, a = obs.color
        return f'''
<sdf version="1.6">
  <model name="{obs.name}">
    <static>false</static>
    <pose>0 0 0 0 0 0</pose>
    <link name="link">
      <gravity>false</gravity>
      <inertial><mass>2.0</mass><inertia><ixx>0.2</ixx><iyy>0.2</iyy><izz>0.2</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>
      <collision name="collision"><geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry></collision>
      <visual name="visual"><geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry><material><ambient>{r:.3f} {g:.3f} {b:.3f} {a:.3f}</ambient><diffuse>{r:.3f} {g:.3f} {b:.3f} {a:.3f}</diffuse></material></visual>
    </link>
  </model>
</sdf>'''

    def make_cylinder_sdf(self, obs: MovingObstacle) -> str:
        r, g, b, a = obs.color
        return f'''
<sdf version="1.6">
  <model name="{obs.name}">
    <static>false</static>
    <pose>0 0 0 0 0 0</pose>
    <link name="link">
      <gravity>false</gravity>
      <inertial><mass>1.0</mass><inertia><ixx>0.1</ixx><iyy>0.1</iyy><izz>0.1</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>
      <collision name="collision"><geometry><cylinder><radius>{obs.radius:.3f}</radius><length>{obs.height:.3f}</length></cylinder></geometry></collision>
      <visual name="visual"><geometry><cylinder><radius>{obs.radius:.3f}</radius><length>{obs.height:.3f}</length></cylinder></geometry><material><ambient>{r:.3f} {g:.3f} {b:.3f} {a:.3f}</ambient><diffuse>{r:.3f} {g:.3f} {b:.3f} {a:.3f}</diffuse></material></visual>
    </link>
  </model>
</sdf>'''

    def request_spawn(self, obs: MovingObstacle):
        if obs.name in self.spawn_pending or obs.name in self.spawned_names:
            return
        x, y = obs.path[0]
        req = SpawnEntity.Request()
        req.name = obs.name
        req.xml = self.make_cylinder_sdf(obs) if obs.obs_type == 'cylinder' else self.make_box_sdf(obs)
        req.robot_namespace = ''
        pose = Pose()
        pose.position.x = float(x)
        pose.position.y = float(y)
        pose.position.z = float(obs.z)
        pose.orientation.w = 1.0
        req.initial_pose = pose
        future = self.spawn_client.call_async(req)
        future.add_done_callback(lambda fut, name=obs.name: self.on_spawn_response(name, fut))
        self.spawn_pending.add(obs.name)
        self.spawn_requested_time[obs.name] = self.get_clock().now().nanoseconds / 1e9
        self.current_positions[obs.name] = (float(x), float(y))
        self.get_logger().info(f'请求生成动态障碍物：{obs.name}，初始位置=({x:.2f}, {y:.2f})')

    def on_spawn_response(self, name: str, future):
        self.spawn_pending.discard(name)
        try:
            resp = future.result()
        except Exception as exc:
            self.get_logger().warn(f'动态障碍物 {name} 生成服务调用失败：{exc}')
            return
        status = getattr(resp, 'status_message', '')
        if getattr(resp, 'success', False):
            self.get_logger().info(f'动态障碍物生成服务成功，等待 /model_states 确认：{name}')
        elif 'already exist' in status.lower() or 'already exists' in status.lower():
            self.get_logger().info(f'动态障碍物已存在，等待 /model_states 确认：{name}')
        else:
            self.get_logger().warn(f'动态障碍物 {name} 生成失败：{status}')

    def ensure_spawned(self):
        all_ready = True
        now = self.get_clock().now().nanoseconds / 1e9
        for obs in self.obstacles:
            if obs.name in self.gazebo_entities:
                self.spawned_names.add(obs.name)
                self.spawn_pending.discard(obs.name)
            if obs.name not in self.spawned_names:
                all_ready = False
                self.start_time = None
                requested_at = self.spawn_requested_time.get(obs.name, 0.0)
                if obs.name not in self.spawn_pending or (now - requested_at) > self.spawn_confirm_timeout:
                    self.spawn_pending.discard(obs.name)
                    self.request_spawn(obs)
        if all_ready and self.start_time is None:
            self.start_time = self.get_clock().now().nanoseconds / 1e9
            self.get_logger().info('全部动态障碍物已确认存在，开始周期移动。')

    def position_on_path(self, obs: MovingObstacle, t: float) -> Tuple[float, float]:
        pts = obs.path
        if len(pts) == 2:
            a, b = pts[0], pts[1]
            dist = math.hypot(b[0] - a[0], b[1] - a[1])
            period = max(2.0 * dist / obs.speed, 1.0)
            r = (t % period) / period
            k = 2.0 * r if r <= 0.5 else 2.0 * (1.0 - r)
            return a[0] + (b[0] - a[0]) * k, a[1] + (b[1] - a[1]) * k

        segments = []
        total = 0.0
        end_index = len(pts) if obs.loop else len(pts) - 1
        for i in range(end_index):
            a = pts[i]
            b = pts[(i + 1) % len(pts)]
            d = math.hypot(b[0] - a[0], b[1] - a[1])
            if d > 1e-6:
                segments.append((a, b, d))
                total += d
        if total < 1e-6:
            return pts[0]
        s = (t * obs.speed) % total if obs.loop else min(t * obs.speed, total)
        acc = 0.0
        for a, b, d in segments:
            if acc + d >= s:
                k = (s - acc) / d
                return a[0] + (b[0] - a[0]) * k, a[1] + (b[1] - a[1]) * k
            acc += d
        return segments[-1][1]

    def update_obstacles(self):
        if self.start_time is None:
            return
        now = self.get_clock().now().nanoseconds / 1e9
        if now <= 0.0:
            return
        t = max(now - self.start_time, 0.0)
        for obs in self.obstacles:
            if obs.name not in self.spawned_names or obs.name not in self.gazebo_entities:
                self.spawned_names.discard(obs.name)
                continue
            x, y = self.position_on_path(obs, t)
            if self.avoid_robot_collision and self.robot_xy is not None:
                rx, ry = self.robot_xy
                if math.hypot(x - rx, y - ry) < self.robot_safety_radius:
                    x, y = self.current_positions.get(obs.name, (x, y))
                else:
                    self.current_positions[obs.name] = (float(x), float(y))
            else:
                self.current_positions[obs.name] = (float(x), float(y))

            state = EntityState()
            state.name = obs.name
            state.reference_frame = 'world'
            state.pose.position.x = float(x)
            state.pose.position.y = float(y)
            state.pose.position.z = float(obs.z)
            state.pose.orientation.w = 1.0
            req = SetEntityState.Request()
            req.state = state
            future = self.set_state_client.call_async(req)
            future.add_done_callback(lambda fut, name=obs.name: self.on_set_state_response(name, fut))


    def on_set_state_response(self, name: str, future):
        try:
            resp = future.result()
        except Exception:
            return
        status = getattr(resp, 'status_message', '')
        if not getattr(resp, 'success', True) and 'does not exist' in status.lower():
            self.spawned_names.discard(name)
            self.spawn_pending.discard(name)
            self.current_positions.pop(name, None)
            self.start_time = None
            if name not in self.missing_warned:
                self.get_logger().warn(f'Gazebo 返回 {name} 不存在，已加入重生成队列。')
                self.missing_warned.add(name)


def main(args=None):
    rclpy.init(args=args)
    node = DynamicObstacleManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
