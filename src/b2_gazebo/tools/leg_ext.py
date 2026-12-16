#!/usr/bin/env python3
"""从 /joint_states 直接算四条腿的伸展量变化，判断是否对称抬腿。"""
import math
import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

L = 0.35
q = {}
samples = {}


class S(Node):
    def __init__(self):
        super().__init__('leg_ext')
        self.create_subscription(JointState, '/joint_states', self.cb, 10)

    def cb(self, m):
        for i, n in enumerate(m.name):
            q[n] = m.position[i]
        for leg in ('FL', 'FR', 'RL', 'RR'):
            t = q.get('%s_thigh_joint' % leg)
            c = q.get('%s_calf_joint' % leg)
            if t is not None and c is not None:
                ext = L * (math.cos(t) + math.cos(c))
                samples.setdefault(leg, []).append(ext)


rclpy.init()
n = S()
t0 = time.time()
while time.time() - t0 < 7.0:
    rclpy.spin_once(n, timeout_sec=0.02)
rclpy.shutdown()

for leg in ('FL', 'FR', 'RL', 'RR'):
    v = samples.get(leg, [])
    if v:
        print('%s: ext min=%.3f max=%.3f  抬腿=%.3f m' % (leg, min(v), max(v), max(v) - min(v)))
