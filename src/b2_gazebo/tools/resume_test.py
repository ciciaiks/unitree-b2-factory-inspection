#!/usr/bin/env python3
"""检查暂停->恢复时关节目标是否跳变（不该跳）。"""
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from geometry_msgs.msg import Twist

rows = []


class S(Node):
    def __init__(self):
        super().__init__('resume')
        self.vals = None
        self.create_subscription(Float64MultiArray,
                                 '/forward_position_controller/commands', self.c, 10)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)

    def c(self, m):
        if len(m.data) >= 12 and self.vals is not None:
            rows.append((time.time(), list(m.data)))


rclpy.init()
n = S()
n.vals = [0.0] * 12
t0 = time.time()
while time.time() - t0 < 1.0:
    rclpy.spin_once(n, timeout_sec=0.02)

tw = Twist()
tw.linear.x = 0.3
# 走 3 s
t0 = time.time()
while time.time() - t0 < 3.0:
    n.pub.publish(tw)
    rclpy.spin_once(n, timeout_sec=0.02)
# 停 2 s（发零）
stop = Twist()
t0 = time.time()
while time.time() - t0 < 2.0:
    n.pub.publish(stop)
    rclpy.spin_once(n, timeout_sec=0.02)
# 再走 3 s
t0 = time.time()
while time.time() - t0 < 3.0:
    n.pub.publish(tw)
    rclpy.spin_once(n, timeout_sec=0.02)
rclpy.shutdown()

if len(rows) < 20:
    print('样本不足', len(rows))
else:
    # 找最大的相邻跳变
    worst = 0.0
    when = 0
    for (t1, a), (t2, b) in zip(rows, rows[1:]):
        d = max(abs(x - y) for x, y in zip(a, b))
        if d > worst:
            worst = d
            when = t2
    print('最大单步跳变 %.3f rad（发生在 t+%.2f s）' % (worst, when - rows[0][0]))
    print('样本数', len(rows))
