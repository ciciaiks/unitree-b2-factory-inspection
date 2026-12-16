#!/usr/bin/env python3
"""虚拟保险杠：把 /cmd_vel 变成本地安全的 /cmd_vel_safe。

为什么需要它：
  仿真的 B2 是"运动学底盘"（planar_move 直接设位姿 + 静态刚体），这样永远不会
  侧翻，但也就意味着它不会被墙挡住——手动遥控会穿模。真实巡检机器人不会靠
  碰撞来停车，而是"离障碍太近就停"，这个节点就是这层安全逻辑。

工作方式：
  1. 订阅 /cmd_vel（Nav2 或键盘发来的原始指令）；
  2. 订阅 /scan，按机头/机尾/左/右四个扇区取最近障碍距离；
  3. 换算成"机身边缘到障碍的净空"，小于阈值就把对应方向的速度置零；
  4. 以固定频率把处理后的指令发到 /cmd_vel_safe，底盘插件订阅这个话题。

参数（都可以用 --ros-args -p 覆盖）：
  front_margin / back_margin / side_margin : 净空阈值，单位 m
  half_length / half_width / lidar_x       : B2 的几何尺寸
  sector_deg                               : 前后扇区的半角（度）
  cmd_timeout                              : 多久没收到指令就发停车
"""

import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import LaserScan


def _wrap(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


class BumperGuard(Node):
    def __init__(self):
        super().__init__('bumper_guard')

        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('in_topic', '/cmd_vel')
        self.declare_parameter('out_topic', '/cmd_vel_safe')
        self.declare_parameter('front_margin', 0.12)
        self.declare_parameter('back_margin', 0.12)
        self.declare_parameter('side_margin', 0.10)
        self.declare_parameter('half_length', 0.56)
        self.declare_parameter('half_width', 0.28)
        self.declare_parameter('lidar_x', 0.342)
        self.declare_parameter('sector_deg', 25.0)
        self.declare_parameter('rate', 20.0)
        self.declare_parameter('cmd_timeout', 0.5)

        self.front_margin = float(self.get_parameter('front_margin').value)
        self.back_margin = float(self.get_parameter('back_margin').value)
        self.side_margin = float(self.get_parameter('side_margin').value)
        self.half_length = float(self.get_parameter('half_length').value)
        self.half_width = float(self.get_parameter('half_width').value)
        self.lidar_x = float(self.get_parameter('lidar_x').value)
        self.sector = math.radians(float(self.get_parameter('sector_deg').value))
        self.cmd_timeout = float(self.get_parameter('cmd_timeout').value)

        self._scan = None
        self._cmd = Twist()
        self._cmd_stamp = None
        self._blocked = ''

        scan_topic = str(self.get_parameter('scan_topic').value)
        in_topic = str(self.get_parameter('in_topic').value)
        out_topic = str(self.get_parameter('out_topic').value)

        self.pub = self.create_publisher(Twist, out_topic, 10)
        self.create_subscription(LaserScan, scan_topic, self._on_scan, 10)
        self.create_subscription(Twist, in_topic, self._on_cmd, 10)

        self.create_timer(1.0 / float(self.get_parameter('rate').value), self._tick)
        self.get_logger().info(
            '保险杠已启用：%s -> %s（前 %.2f m / 后 %.2f m / 侧 %.2f m）'
            % (in_topic, out_topic, self.front_margin,
               self.back_margin, self.side_margin))

    # ---------- 回调 ----------
    def _on_scan(self, msg):
        self._scan = msg

    def _on_cmd(self, msg):
        self._cmd = msg
        self._cmd_stamp = self.get_clock().now()

    # ---------- 几何 ----------
    def _min_in_sector(self, center: float) -> float:
        """返回 [center-sector, center+sector] 范围内最近的有效距离。"""
        scan = self._scan
        if scan is None or not scan.ranges:
            return float('inf')
        amin, inc = scan.angle_min, scan.angle_increment
        rmin, rmax = scan.range_min, scan.range_max
        best = float('inf')
        for i, r in enumerate(scan.ranges):
            if not math.isfinite(r) or r < rmin or r > rmax:
                continue
            if abs(_wrap(amin + i * inc - center)) <= self.sector:
                if r < best:
                    best = r
        return best

    def _clearance(self, front_range, back_range, left_range, right_range):
        # 雷达在机身前方 lidar_x 处，换算到四个边的净空
        front = front_range - (self.half_length - self.lidar_x)
        back = back_range - (self.half_length + self.lidar_x)
        left = left_range - self.half_width
        right = right_range - self.half_width
        return front, back, left, right

    # ---------- 主循环 ----------
    def _tick(self):
        cmd = Twist()
        now = self.get_clock().now()

        # 超时保护：上游（Nav2/键盘）挂了就停车
        if self._cmd_stamp is None or \
                (now - self._cmd_stamp).nanoseconds / 1e9 > self.cmd_timeout:
            cmd.linear.x = 0.0
            cmd.linear.y = 0.0
            cmd.angular.z = 0.0
            self._blocked = ''
            self.pub.publish(cmd)
            return

        vx = self._cmd.linear.x
        vy = self._cmd.linear.y
        wz = self._cmd.angular.z

        front_r = self._min_in_sector(0.0)
        back_r = self._min_in_sector(math.pi)
        left_r = self._min_in_sector(math.pi / 2.0)
        right_r = self._min_in_sector(-math.pi / 2.0)
        front, back, left, right = self._clearance(front_r, back_r, left_r, right_r)

        blocked = []
        if vx > 0.0 and front < self.front_margin:
            vx = 0.0
            blocked.append('前方%.2fm' % front)
        if vx < 0.0 and back < self.back_margin:
            vx = 0.0
            blocked.append('后方%.2fm' % back)
        if vy > 0.0 and left < self.side_margin:
            vy = 0.0
            blocked.append('左侧%.2fm' % left)
        if vy < 0.0 and right < self.side_margin:
            vy = 0.0
            blocked.append('右侧%.2fm' % right)

        if blocked:
            text = ','.join(blocked)
            if text != self._blocked:
                self.get_logger().warn('保险杠拦截：%s，已停止该方向' % text)
                self._blocked = text
        else:
            self._blocked = ''

        cmd.linear.x = max(-0.6, min(0.6, vx))
        cmd.linear.y = max(-0.4, min(0.4, vy))
        cmd.angular.z = max(-1.2, min(1.2, wz))
        self.pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = BumperGuard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
