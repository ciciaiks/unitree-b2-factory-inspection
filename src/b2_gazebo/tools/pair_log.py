#!/usr/bin/env python3
"""同时打印 FL 大腿的指令与实测，判断是步态问题还是控制器问题。"""
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import JointState

rows = []


class S(Node):
    def __init__(self):
        super().__init__('pair')
        self.cmd = None
        self.q = {}
        self.create_subscription(Float64MultiArray,
                                 '/forward_position_controller/commands', self.c, 10)
        self.create_subscription(JointState, '/joint_states', self.j, 10)

    def c(self, m):
        if len(m.data) >= 12:
            self.cmd = list(m.data)

    def j(self, m):
        for i, n in enumerate(m.name):
            self.q[n] = m.position[i]
        if self.cmd and 'FL_thigh_joint' in self.q:
            rows.append((self.cmd[1], self.cmd[2], self.q['FL_thigh_joint'], self.q['FL_calf_joint']))


rclpy.init()
n = S()
t0 = time.time()
while time.time() - t0 < 4.0:
    rclpy.spin_once(n, timeout_sec=0.02)
rclpy.shutdown()

print('samples', len(rows))
step = max(1, len(rows) // 20)
for i in range(0, len(rows), step):
    t, c, a, b = rows[i]
    print('cmd_thigh=%+.3f cmd_calf=%+.3f | act_thigh=%+.3f act_calf=%+.3f' % (t, c, a, b))
