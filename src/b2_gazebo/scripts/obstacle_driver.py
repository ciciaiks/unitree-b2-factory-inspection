#!/usr/bin/env python3
"""动态障碍物驱动：让三个障碍物在三条巡检路段的中点垂直穿越。

场景里预置了 3 个静态圆柱 `dyn_obs_1/2/3`（初始停在东北角，不挡路）。
本节点启动后把它们分别放到下面三条线段的起点，并沿线段匀速往返：

    dyn_obs_1  A→B 路段中点 (0, 3.4) 的垂线：x=0，  y 从 1.4 → 5.4
    dyn_obs_2  B→C 路段中点 (8, 0)   的垂线：y=0，  x 从 6.0 → 10.0
    dyn_obs_3  C→D 路段中点 (0,-3.4) 的垂线：x=0，  y 从 -5.4 → -1.4

三个障碍物相位错开 1/3 周期，所以不会同步摆动。

为什么要"垂直穿越"：机器人必须经过路段中点，垂直移动的障碍物一定会在某个时刻
切到它的前进方向，这样才测得出"是否真的会避让"，比把桶放在路边有意义得多。

安全机制：障碍物离机器人 < safe_distance 时冻结（`gz model` 是瞬移，不冻结就会
穿模，导致激光看到 0m、保险杠拦截、DWB 报 No valid trajectories）。

用法：
  ros2 run b2_gazebo obstacle_driver.py
  ros2 run b2_gazebo obstacle_driver.py --ros-args -p speed:=0.6 -p safe_distance:=1.5

确认它工作：
  gz model -m dyn_obs_1 -i     # 位姿应该每秒在变
"""

import math
import subprocess

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node

# 模型名, 线段起点, 线段终点（线段垂直于对应路段，且过路段中点）
LINES = [
    ('dyn_obs_1', (0.0, 1.4), (0.0, 5.4)),      # A-B 中点 (0, 3.4)
    ('dyn_obs_2', (6.0, 0.0), (10.0, 0.0)),     # B-C 中点 (8, 0)
    ('dyn_obs_3', (0.0, -5.4), (0.0, -1.4)),    # C-D 中点 (0, -3.4)
]


class ObstacleDriver(Node):
    def __init__(self):
        super().__init__('obstacle_driver')

        self.declare_parameter('speed', 0.4)          # m/s
        self.declare_parameter('safe_distance', 1.2)  # m，太近就冻结
        self.declare_parameter('period', 0.2)         # s，刷新周期
        self.declare_parameter('enabled', True)

        self.speed = float(self.get_parameter('speed').value)
        self.safe = float(self.get_parameter('safe_distance').value)
        self.enabled = bool(self.get_parameter('enabled').value)

        self.robot = None
        self.t0 = None
        self.frozen = set()

        self.create_subscription(Odometry, '/odom', self._on_odom, 10)
        self.create_timer(float(self.get_parameter('period').value), self._tick)

        for name, p1, p2 in LINES:
            self.get_logger().info(
                '%s: (%.1f,%.1f) ↔ (%.1f,%.1f)，速度 %.2f m/s'
                % (name, p1[0], p1[1], p2[0], p2[1], self.speed))
        self.get_logger().info(
            '动态障碍已启动（相距 < %.1fm 时冻结）' % self.safe)

    # ---------- 回调 ----------
    def _on_odom(self, msg):
        p = msg.pose.pose.position
        self.robot = (p.x, p.y)

    # ---------- 主循环 ----------
    def _tick(self):
        if not self.enabled or self.robot is None:
            return
        if self.t0 is None:
            self.t0 = self._now()

        t = self._now() - self.t0
        report = []

        for i, (name, p1, p2) in enumerate(LINES):
            length = math.hypot(p2[0] - p1[0], p2[1] - p1[1])
            if length < 1e-3:
                continue
            # 每个障碍物相位错开 1/3 周期（三角波）
            travel = (t * self.speed + i * 2.0 * length / 3.0) % (2.0 * length)
            ratio = travel / length if travel <= length else (2.0 * length - travel) / length
            x = p1[0] + (p2[0] - p1[0]) * ratio
            y = p1[1] + (p2[1] - p1[1]) * ratio

            if math.hypot(x - self.robot[0], y - self.robot[1]) < self.safe:
                if name not in self.frozen:
                    self.get_logger().warn('%s 距机器人 < %.1fm，暂停' % (name, self.safe))
                    self.frozen.add(name)
                continue
            self.frozen.discard(name)
            self._place(name, x, y)
            report.append('%s(%.1f,%.1f)' % (name, x, y))

        if report:
            self.get_logger().info(
                '障碍位置 ' + '  '.join(report), throttle_duration_sec=3.0)

    # ---------- 工具 ----------
    def _now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def _place(self, name, x, y):
        try:
            subprocess.run(
                ['gz', 'model', '-m', name, '-x', '%.3f' % x, '-y', '%.3f' % y],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                timeout=1.0, check=False)
        except Exception as exc:      # noqa: BLE001 - 调试工具
            self.get_logger().warn('移动 %s 失败: %s' % (name, exc))


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
