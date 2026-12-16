#!/usr/bin/env python3
"""验证：停下后关节目标是否保持（不回中立位）。"""
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray

vals = []


class S(Node):
    def __init__(self):
        super().__init__('hold')
        self.create_subscription(Float64MultiArray,
                                 '/forward_position_controller/commands', self.c, 10)

    def c(self, m):
        if len(m.data) >= 12:
            vals.append((time.time(), list(m.data)))


rclpy.init()
n = S()
t0 = time.time()
while time.time() - t0 < 12:
    rclpy.spin_once(n, timeout_sec=0.02)
rclpy.shutdown()

if len(vals) < 50:
    print('样本不足', len(vals))
else:
    # 找最后一段"目标不再变化"的区间
    last = vals[-1][1]
    i = len(vals) - 1
    while i > 0 and max(abs(a - b) for a, b in zip(vals[i - 1][1], last)) < 1e-3:
        i -= 1
    print('停止后不变的目标持续 %.2f s（越大说明保持住了）' % (vals[-1][0] - vals[i][0]))
    print('最后目标前 3 个: %s' % ['%.2f' % x for x in last[:3]])
