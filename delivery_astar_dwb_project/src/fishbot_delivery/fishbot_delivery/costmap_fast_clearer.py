#!/usr/bin/env python3
"""Scan-only dynamic-residual costmap cleaner.

This node intentionally avoids Gazebo-only information such as model names or
/model_states. In a real robot there is no obstacle name like ``moving_person``;
the robot only receives laser returns.

The cleaner therefore uses a conservative temporal LaserScan rule:
1) while the robot is nearly stopped, remember short-lived near obstacles seen
   in laser sectors;
2) if those same sectors become clear for a continuous time window, the obstacle
   is considered to have moved away;
3) only then request a local costmap clear, and only if the front sector is not
   currently blocked by a real obstacle.

Static obstacles are continuously observed by the laser and therefore do not
satisfy the "seen then disappeared" condition. Normal clearing should still be
handled primarily by ObstacleLayer raytracing. This node is only a safety net for
rare residual local-costmap ghosts after a dynamic obstacle leaves.
"""
import math
from typing import List, Optional

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from nav2_msgs.srv import ClearEntireCostmap


def finite_positive(v: float) -> bool:
    return math.isfinite(v) and v > 0.0


class CostmapFastClearer(Node):
    def __init__(self):
        super().__init__('costmap_fast_clearer')

        self.declare_parameter('enabled', True)
        self.declare_parameter('local_interval', 1.0)
        self.declare_parameter('startup_delay', 25.0)
        self.declare_parameter('cmd_topic', '/cmd_vel_safe')
        self.declare_parameter('scan_topic', '/scan')

        self.declare_parameter('linear_stop_threshold', 0.035)
        self.declare_parameter('angular_stop_threshold', 0.12)
        self.declare_parameter('cmd_stale_timeout', 1.0)
        self.declare_parameter('min_stopped_duration', 2.0)

        # If the front is really blocked now, never clear. This prevents a newly
        # inserted Gazebo static box from being erased repeatedly.
        self.declare_parameter('front_angle_deg', 35.0)
        self.declare_parameter('front_block_distance', 0.90)
        self.declare_parameter('scan_timeout', 0.6)

        # Temporal scan-only dynamic detection.
        self.declare_parameter('sector_count', 72)
        self.declare_parameter('track_angle_deg', 170.0)
        self.declare_parameter('dynamic_obstacle_distance', 1.80)
        self.declare_parameter('sector_clear_distance', 2.30)
        self.declare_parameter('min_seen_duration', 0.20)
        self.declare_parameter('clear_confirm_duration', 1.20)
        self.declare_parameter('event_recent_timeout', 10.0)
        self.declare_parameter('clear_cooldown', 6.0)
        self.declare_parameter('max_tracking_linear', 0.04)
        self.declare_parameter('max_tracking_angular', 0.12)

        self.enabled = bool(self.get_parameter('enabled').value)
        self.local_interval = float(self.get_parameter('local_interval').value)
        self.startup_delay = float(self.get_parameter('startup_delay').value)
        self.cmd_topic = str(self.get_parameter('cmd_topic').value)
        self.scan_topic = str(self.get_parameter('scan_topic').value)

        self.linear_stop_threshold = float(self.get_parameter('linear_stop_threshold').value)
        self.angular_stop_threshold = float(self.get_parameter('angular_stop_threshold').value)
        self.cmd_stale_timeout = float(self.get_parameter('cmd_stale_timeout').value)
        self.min_stopped_duration = float(self.get_parameter('min_stopped_duration').value)

        self.front_angle = math.radians(float(self.get_parameter('front_angle_deg').value))
        self.front_block_distance = float(self.get_parameter('front_block_distance').value)
        self.scan_timeout = float(self.get_parameter('scan_timeout').value)

        self.sector_count = max(12, int(self.get_parameter('sector_count').value))
        self.track_angle = math.radians(float(self.get_parameter('track_angle_deg').value))
        self.dynamic_obstacle_distance = float(self.get_parameter('dynamic_obstacle_distance').value)
        self.sector_clear_distance = float(self.get_parameter('sector_clear_distance').value)
        self.min_seen_duration = float(self.get_parameter('min_seen_duration').value)
        self.clear_confirm_duration = float(self.get_parameter('clear_confirm_duration').value)
        self.event_recent_timeout = float(self.get_parameter('event_recent_timeout').value)
        self.clear_cooldown = float(self.get_parameter('clear_cooldown').value)
        self.max_tracking_linear = float(self.get_parameter('max_tracking_linear').value)
        self.max_tracking_angular = float(self.get_parameter('max_tracking_angular').value)
        self.current_linear = 0.0
        self.current_angular = 0.0

        self.latest_cmd: Optional[Twist] = None
        self.latest_cmd_time = None
        self.stopped_since = None
        self.latest_scan: Optional[LaserScan] = None
        self.latest_scan_time = None
        self.started_at = self.get_clock().now()
        self.local_inflight = False
        self.last_clear_time = None
        self.last_skip_log = self.get_clock().now()

        # Per-sector temporal state. These store rclpy Time objects or None.
        self.sector_seen_since: List[Optional[object]] = [None] * self.sector_count
        self.sector_last_seen: List[Optional[object]] = [None] * self.sector_count
        self.sector_clear_since: List[Optional[object]] = [None] * self.sector_count
        self.sector_event_ready: List[bool] = [False] * self.sector_count
        self.last_dynamic_like_event = None

        self.local_client = self.create_client(ClearEntireCostmap, '/local_costmap/clear_entirely_local_costmap')
        self.create_subscription(Twist, self.cmd_topic, self.on_cmd, 20)
        self.create_subscription(LaserScan, self.scan_topic, self.on_scan, 20)

        if self.enabled and self.local_interval > 0.0:
            self.create_timer(self.local_interval, self.try_clear_local)

        self.get_logger().info(
            '雷达时序残影清理节点启动：enabled=%s, interval=%.1fs, stopped_duration=%.1fs, '
            'front_block=%.2fm, dynamic_dist=%.2fm, sector_clear=%.2fm, 仅在车体低速/低角速度时学习雷达时序，不依赖 Gazebo 模型名称。' % (
                self.enabled, self.local_interval, self.min_stopped_duration,
                self.front_block_distance, self.dynamic_obstacle_distance, self.sector_clear_distance
            )
        )

    def on_cmd(self, msg: Twist):
        self.latest_cmd = msg
        self.latest_cmd_time = self.get_clock().now()
        linear = math.hypot(msg.linear.x, msg.linear.y)
        angular = abs(msg.angular.z)
        self.current_linear = linear
        self.current_angular = angular
        stopped = linear <= self.linear_stop_threshold and angular <= self.angular_stop_threshold
        if stopped:
            if self.stopped_since is None:
                self.stopped_since = self.latest_cmd_time
        else:
            self.stopped_since = None

    def on_scan(self, msg: LaserScan):
        self.latest_scan = msg
        self.latest_scan_time = self.get_clock().now()
        # Do not learn dynamic-residue candidates while the robot is rotating or
        # driving. Otherwise static walls/buildings sweep across scan sectors
        # and look like "appeared then disappeared" dynamic obstacles.
        if self.motion_allows_dynamic_tracking():
            self.update_sector_history(msg, self.latest_scan_time)
        else:
            self.reset_sector_tracking()

    def after_startup_delay(self) -> bool:
        elapsed = (self.get_clock().now() - self.started_at).nanoseconds / 1e9
        return elapsed >= self.startup_delay

    def cmd_is_stopped_long_enough(self) -> bool:
        now = self.get_clock().now()
        if self.latest_cmd_time is None:
            return False
        age = (now - self.latest_cmd_time).nanoseconds / 1e9
        if age > self.cmd_stale_timeout:
            return False
        if self.stopped_since is None:
            return False
        stopped_time = (now - self.stopped_since).nanoseconds / 1e9
        return stopped_time >= self.min_stopped_duration

    def scan_is_fresh(self) -> bool:
        if self.latest_scan is None or self.latest_scan_time is None:
            return False
        age = (self.get_clock().now() - self.latest_scan_time).nanoseconds / 1e9
        return age <= self.scan_timeout

    def motion_allows_dynamic_tracking(self) -> bool:
        return self.current_linear <= self.max_tracking_linear and self.current_angular <= self.max_tracking_angular

    def reset_sector_tracking(self):
        self.sector_seen_since = [None] * self.sector_count
        self.sector_last_seen = [None] * self.sector_count
        self.sector_clear_since = [None] * self.sector_count
        self.sector_event_ready = [False] * self.sector_count

    def front_is_blocked_now(self) -> bool:
        return self.min_distance_in_angle(self.front_angle) < self.front_block_distance

    def sector_width(self) -> float:
        return (2.0 * self.track_angle) / self.sector_count

    def angle_to_sector(self, angle: float) -> Optional[int]:
        if angle < -self.track_angle or angle > self.track_angle:
            return None
        idx = int((angle + self.track_angle) / self.sector_width())
        return max(0, min(self.sector_count - 1, idx))

    def sector_min_ranges(self, scan: LaserScan) -> List[float]:
        mins = [math.inf] * self.sector_count
        angle = scan.angle_min
        for r in scan.ranges:
            a = math.atan2(math.sin(angle), math.cos(angle))
            idx = self.angle_to_sector(a)
            if idx is not None:
                if finite_positive(r):
                    mins[idx] = min(mins[idx], max(float(r), float(scan.range_min)))
                elif math.isinf(r):
                    pass
            angle += scan.angle_increment
        return mins

    def update_sector_history(self, scan: LaserScan, now):
        mins = self.sector_min_ranges(scan)
        for i, d in enumerate(mins):
            occupied = d <= self.dynamic_obstacle_distance
            clear = d >= self.sector_clear_distance

            if occupied:
                if self.sector_seen_since[i] is None:
                    self.sector_seen_since[i] = now
                self.sector_last_seen[i] = now
                self.sector_clear_since[i] = None

                seen_time = (now - self.sector_seen_since[i]).nanoseconds / 1e9
                if seen_time >= self.min_seen_duration:
                    # Something was really present here for more than one scan.
                    self.sector_event_ready[i] = True
            else:
                self.sector_seen_since[i] = None
                if clear:
                    if self.sector_clear_since[i] is None:
                        self.sector_clear_since[i] = now
                    if self.sector_event_ready[i] and self.sector_last_seen[i] is not None:
                        clear_time = (now - self.sector_clear_since[i]).nanoseconds / 1e9
                        recent_time = (now - self.sector_last_seen[i]).nanoseconds / 1e9
                        if clear_time >= self.clear_confirm_duration and recent_time <= self.event_recent_timeout:
                            self.last_dynamic_like_event = now
                            self.sector_event_ready[i] = False
                            self.get_logger().info(
                                '雷达检测到一个障碍物在扇区 %d 出现后离开，记录为动态残影候选。' % i
                            )
                else:
                    # Unknown / medium distance: keep previous event flag, but do
                    # not start a clear confirmation window.
                    self.sector_clear_since[i] = None

    def dynamic_like_event_recently(self) -> bool:
        if self.last_dynamic_like_event is None:
            return False
        age = (self.get_clock().now() - self.last_dynamic_like_event).nanoseconds / 1e9
        return age <= self.event_recent_timeout

    def cooldown_finished(self) -> bool:
        if self.last_clear_time is None:
            return True
        age = (self.get_clock().now() - self.last_clear_time).nanoseconds / 1e9
        return age >= self.clear_cooldown

    def min_distance_in_angle(self, half_angle: float) -> float:
        scan = self.latest_scan
        if scan is None or not scan.ranges:
            return 0.0
        best = math.inf
        angle = scan.angle_min
        for r in scan.ranges:
            a = math.atan2(math.sin(angle), math.cos(angle))
            if abs(a) <= half_angle:
                if finite_positive(r):
                    best = min(best, max(float(r), float(scan.range_min)))
                elif math.isinf(r):
                    pass
            angle += scan.angle_increment
        return best

    def try_clear_local(self):
        if not self.enabled or self.local_inflight or not self.after_startup_delay():
            return
        if not self.scan_is_fresh():
            return
        if not self.cmd_is_stopped_long_enough():
            return
        if not self.motion_allows_dynamic_tracking():
            return
        if not self.cooldown_finished():
            return
        if self.front_is_blocked_now():
            self._log_skip_throttled('前方雷达仍检测到真实障碍物，不清理 local costmap。')
            return
        if not self.dynamic_like_event_recently():
            self._log_skip_throttled('雷达近期没有检测到“出现后离开”的障碍物，不清理 local costmap。')
            return
        if not self.local_client.service_is_ready():
            return

        self.local_inflight = True
        self.last_clear_time = self.get_clock().now()
        future = self.local_client.call_async(ClearEntireCostmap.Request())
        future.add_done_callback(lambda _f: self._local_done())
        self.get_logger().info('根据雷达时序判定为动态障碍物残影，已请求清理 local costmap。')

    def _local_done(self):
        self.local_inflight = False

    def _log_skip_throttled(self, text: str):
        now = self.get_clock().now()
        if (now - self.last_skip_log).nanoseconds / 1e9 > 10.0:
            self.get_logger().info(text)
            self.last_skip_log = now


def main(args=None):
    rclpy.init(args=args)
    node = CostmapFastClearer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
