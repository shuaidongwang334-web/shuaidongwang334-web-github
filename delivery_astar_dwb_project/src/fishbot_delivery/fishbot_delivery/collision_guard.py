#!/usr/bin/env python3
"""Safety velocity limiter between Nav2 /cmd_vel and the diff-drive controller.

The guard is not a planner. It only prevents blind forward motion when a real
obstacle is directly in the robot's heading direction. It deliberately keeps
angular velocity whenever possible so DWB can rotate around newly inserted
static obstacles instead of being locked in place.
"""
import math
from typing import Optional

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan


def finite_positive(v: float) -> bool:
    return math.isfinite(v) and v > 0.0


class CollisionGuard(Node):
    def __init__(self):
        super().__init__('collision_guard')

        self.declare_parameter('input_cmd_topic', '/cmd_vel')
        self.declare_parameter('output_cmd_topic', '/cmd_vel_safe')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('control_rate', 30.0)

        # Three sectors: narrow emergency, medium stop, wider slow-down.
        self.declare_parameter('emergency_angle_deg', 14.0)
        self.declare_parameter('stop_angle_deg', 24.0)
        self.declare_parameter('slow_angle_deg', 38.0)

        self.declare_parameter('robot_radius', 0.20)
        self.declare_parameter('emergency_distance', 0.24)
        self.declare_parameter('stop_distance', 0.42)
        self.declare_parameter('slow_distance', 1.00)
        self.declare_parameter('ttc_stop', 0.90)
        self.declare_parameter('cmd_timeout', 0.50)
        self.declare_parameter('scan_timeout', 0.35)
        self.declare_parameter('allow_turn_when_stopping', True)
        self.declare_parameter('min_turn_abs_when_stopped', 0.12)
        self.declare_parameter('spin_escape_enabled', True)
        self.declare_parameter('spin_detect_linear_max', 0.035)
        self.declare_parameter('spin_detect_angular_min', 0.42)
        self.declare_parameter('spin_detect_duration', 5.0)
        self.declare_parameter('spin_escape_duration', 1.0)
        self.declare_parameter('spin_escape_speed', -0.055)
        self.declare_parameter('spin_escape_cooldown', 8.0)
        self.declare_parameter('rear_angle_deg', 35.0)
        self.declare_parameter('rear_clear_distance', 0.70)

        self.input_cmd_topic = str(self.get_parameter('input_cmd_topic').value)
        self.output_cmd_topic = str(self.get_parameter('output_cmd_topic').value)
        self.scan_topic = str(self.get_parameter('scan_topic').value)
        self.control_rate = max(float(self.get_parameter('control_rate').value), 5.0)

        self.emergency_angle = math.radians(float(self.get_parameter('emergency_angle_deg').value))
        self.stop_angle = math.radians(float(self.get_parameter('stop_angle_deg').value))
        self.slow_angle = math.radians(float(self.get_parameter('slow_angle_deg').value))

        self.robot_radius = float(self.get_parameter('robot_radius').value)
        self.emergency_distance = float(self.get_parameter('emergency_distance').value)
        self.stop_distance = float(self.get_parameter('stop_distance').value)
        self.slow_distance = float(self.get_parameter('slow_distance').value)
        self.ttc_stop = float(self.get_parameter('ttc_stop').value)
        self.cmd_timeout = float(self.get_parameter('cmd_timeout').value)
        self.scan_timeout = float(self.get_parameter('scan_timeout').value)
        self.allow_turn_when_stopping = bool(self.get_parameter('allow_turn_when_stopping').value)
        self.min_turn_abs_when_stopped = float(self.get_parameter('min_turn_abs_when_stopped').value)
        self.spin_escape_enabled = bool(self.get_parameter('spin_escape_enabled').value)
        self.spin_detect_linear_max = float(self.get_parameter('spin_detect_linear_max').value)
        self.spin_detect_angular_min = float(self.get_parameter('spin_detect_angular_min').value)
        self.spin_detect_duration = float(self.get_parameter('spin_detect_duration').value)
        self.spin_escape_duration = float(self.get_parameter('spin_escape_duration').value)
        self.spin_escape_speed = float(self.get_parameter('spin_escape_speed').value)
        self.spin_escape_cooldown = float(self.get_parameter('spin_escape_cooldown').value)
        self.rear_angle = math.radians(float(self.get_parameter('rear_angle_deg').value))
        self.rear_clear_distance = float(self.get_parameter('rear_clear_distance').value)

        self.latest_cmd: Optional[Twist] = None
        self.latest_cmd_stamp: Optional[rclpy.time.Time] = None
        self.latest_scan: Optional[LaserScan] = None
        self.latest_scan_stamp: Optional[rclpy.time.Time] = None
        self.last_state = 'pass'
        self.spin_since = None
        self.escape_until = None
        self.last_escape_time = None

        self.create_subscription(Twist, self.input_cmd_topic, self.on_cmd, 20)
        self.create_subscription(LaserScan, self.scan_topic, self.on_scan, 20)
        self.pub = self.create_publisher(Twist, self.output_cmd_topic, 20)
        self.timer = self.create_timer(1.0 / self.control_rate, self.on_timer)

        self.get_logger().info(
            f'安全制动节点已启动：{self.input_cmd_topic} -> {self.output_cmd_topic}, scan={self.scan_topic}'
        )

    def on_cmd(self, msg: Twist):
        self.latest_cmd = msg
        self.latest_cmd_stamp = self.get_clock().now()

    def on_scan(self, msg: LaserScan):
        self.latest_scan = msg
        self.latest_scan_stamp = self.get_clock().now()

    def min_distance_around(self, center_angle: float, half_angle: float) -> float:
        scan = self.latest_scan
        if scan is None or not scan.ranges:
            return math.inf
        best = math.inf
        angle = scan.angle_min
        for r in scan.ranges:
            a = math.atan2(math.sin(angle), math.cos(angle))
            diff = math.atan2(math.sin(a - center_angle), math.cos(a - center_angle))
            if abs(diff) <= half_angle:
                if finite_positive(r):
                    best = min(best, max(float(r), float(scan.range_min)))
                elif math.isinf(r):
                    pass
            angle += scan.angle_increment
        return best

    def min_distance_in_sector(self, half_angle: float) -> float:
        return self.min_distance_around(0.0, half_angle)

    def rear_is_clear(self) -> bool:
        return self.min_distance_around(math.pi, self.rear_angle) >= self.rear_clear_distance

    @staticmethod
    def copy_twist(msg: Twist) -> Twist:
        out = Twist()
        out.linear.x = msg.linear.x
        out.linear.y = msg.linear.y
        out.linear.z = msg.linear.z
        out.angular.x = msg.angular.x
        out.angular.y = msg.angular.y
        out.angular.z = msg.angular.z
        return out

    def publish_stop(self):
        self.pub.publish(Twist())

    def keep_turning_if_possible(self, out: Twist):
        if not self.allow_turn_when_stopping:
            out.angular.z = 0.0
            return
        # Keep DWB's angular command. If DWB gives almost no turn while blocked,
        # add a very small in-place turn so the scan and local planner can find
        # a side gap around inserted static obstacles.
        if abs(out.angular.z) < self.min_turn_abs_when_stopped:
            out.angular.z = self.min_turn_abs_when_stopped

    def publish_escape_velocity(self):
        out = Twist()
        if self.rear_is_clear():
            out.linear.x = self.spin_escape_speed
            out.angular.z = 0.0
        else:
            out.linear.x = 0.0
            out.angular.z = 0.0
        self.pub.publish(out)

    def maybe_start_spin_escape(self, out: Twist, now) -> bool:
        if not self.spin_escape_enabled:
            return False
        if abs(out.linear.x) <= self.spin_detect_linear_max and abs(out.angular.z) >= self.spin_detect_angular_min:
            if self.spin_since is None:
                self.spin_since = now
                return False
            spin_time = (now - self.spin_since).nanoseconds / 1e9
            cooldown_ok = True
            if self.last_escape_time is not None:
                cooldown_ok = (now - self.last_escape_time).nanoseconds / 1e9 >= self.spin_escape_cooldown
            if spin_time >= self.spin_detect_duration and cooldown_ok:
                self.escape_until = now + rclpy.duration.Duration(seconds=self.spin_escape_duration)
                self.last_escape_time = now
                self.spin_since = None
                self.get_logger().warn('检测到长时间原地旋转，执行短距离后退脱困。')
                self.publish_escape_velocity()
                return True
        else:
            self.spin_since = None
        return False

    def on_timer(self):
        now = self.get_clock().now()
        if self.escape_until is not None:
            if now < self.escape_until:
                self.publish_escape_velocity()
                return
            self.escape_until = None

        if self.latest_cmd is None or self.latest_cmd_stamp is None:
            self.publish_stop()
            return
        if (now - self.latest_cmd_stamp).nanoseconds / 1e9 > self.cmd_timeout:
            self.publish_stop()
            return

        out = self.copy_twist(self.latest_cmd)
        if out.linear.x <= 0.0:
            self.pub.publish(out)
            return

        scan_fresh = False
        if self.latest_scan_stamp is not None:
            scan_fresh = (now - self.latest_scan_stamp).nanoseconds / 1e9 <= self.scan_timeout
        if not scan_fresh:
            # Sensor dropout: creep very slowly, but allow rotation.
            out.linear.x = min(out.linear.x, 0.03)
            self.pub.publish(out)
            return

        min_emergency = self.min_distance_in_sector(self.emergency_angle)
        min_stop = self.min_distance_in_sector(self.stop_angle)
        min_slow = self.min_distance_in_sector(self.slow_angle)

        vx = max(out.linear.x, 0.0)
        free_gap = min_stop - self.robot_radius
        ttc = math.inf if vx <= 1e-4 else free_gap / vx

        state = 'pass'
        if min_emergency <= self.emergency_distance:
            out.linear.x = 0.0
            self.keep_turning_if_possible(out)
            state = 'emergency_direct_front'
        elif min_stop <= self.stop_distance or ttc <= self.ttc_stop:
            out.linear.x = 0.0
            self.keep_turning_if_possible(out)
            state = 'front_stop_turn_allowed'
        elif min_slow < self.slow_distance:
            denom = max(self.slow_distance - self.stop_distance, 1e-3)
            ratio = max(0.25, min(1.0, (min_slow - self.stop_distance) / denom))
            out.linear.x *= ratio
            state = 'slow_down'

        if state != self.last_state:
            self.get_logger().warn(
                '安全制动状态: %s, emergency=%.2fm, stop=%.2fm, slow=%.2fm, ttc=%.2fs, vx_in=%.2f, vx_out=%.2f, wz_out=%.2f'
                % (state, min_emergency, min_stop, min_slow, ttc, self.latest_cmd.linear.x, out.linear.x, out.angular.z)
            )
            self.last_state = state

        if self.maybe_start_spin_escape(out, now):
            return
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = CollisionGuard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
