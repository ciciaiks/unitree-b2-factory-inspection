#!/usr/bin/env python3
"""记录 /forward_position_controller/commands，看每条腿的目标是否在变化。"""
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray

vals = []


class S(Node):
    def __init__(self):
        super().__init__('cmdlog')
        self.create_subscription(Float64MultiArray,
                                 '/forward_position_controller/commands',
                                 self.cb, 10)

    def cb(self, m):
        if len(m.data) >= 12:
            vals.append(list(m.data))


rclpy.init()
n = S()
t0 = time.time()
while time.time() - t0 < 6.0:
    rclpy.spin_once(n, timeout_sec=0.02)
rclpy.shutdown()

if not vals:
    print('no commands')
else:
    names = ['FL_t', 'FL_c', 'FR_t', 'FR_c', 'RL_t', 'RL_c', 'RR_t', 'RR_c']
    idx = [1, 2, 4, 5, 7, 8, 10, 11]
    for nm, i in zip(names, idx):
        v = [x[i] for x in vals]
        print('%-6s n=%d min=%+.3f max=%+.3f amp=%.3f' % (nm, len(v), min(v), max(v), max(v) - min(v)))
