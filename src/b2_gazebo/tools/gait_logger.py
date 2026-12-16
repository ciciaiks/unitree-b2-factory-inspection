#!/usr/bin/env python3
"""记录 /joint_targets 与 /joint_states 到 CSV，用于逐帧比对。"""
import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

JOINTS = [
    'FL_hip_joint', 'FL_thigh_joint', 'FL_calf_joint',
    'FR_hip_joint', 'FR_thigh_joint', 'FR_calf_joint',
    'RL_hip_joint', 'RL_thigh_joint', 'RL_calf_joint',
    'RR_hip_joint', 'RR_thigh_joint', 'RR_calf_joint',
]


class Logger(Node):
    def __init__(self):
        super().__init__('gait_logger')
        self.tgt = None
        self.q = {}
        self.rows = []
        self.t0 = None
        self.create_subscription(Float64MultiArray, '/joint_targets', self.on_tgt, 10)
        self.create_subscription(JointState, '/joint_states', self.on_js, 10)

    def on_tgt(self, msg):
        if len(msg.data) >= 12:
            self.tgt = list(msg.data)

    def on_js(self, msg):
        for i, n in enumerate(msg.name):
            if i < len(msg.position):
                self.q[n] = msg.position[i]
        if self.tgt is None or len(self.q) < 12:
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.t0 is None:
            self.t0 = stamp
        row = [stamp - self.t0]
        row += self.tgt
        row += [self.q.get(n, 0.0) for n in JOINTS]
        self.rows.append(row)


def main():
    dur = float(sys.argv[1]) if len(sys.argv) > 1 else 6.0
    out = sys.argv[2] if len(sys.argv) > 2 else '/tmp/gait.csv'
    rclpy.init()
    n = Logger()
    t0 = time.time()
    while time.time() - t0 < dur:
        rclpy.spin_once(n, timeout_sec=0.01)
    rclpy.shutdown()
    with open(out, 'w') as f:
        f.write('t,' + ','.join('tgt_' + j for j in JOINTS) + ','
                + ','.join('act_' + j for j in JOINTS) + '\n')
        for r in n.rows:
            f.write(','.join('%.5f' % v for v in r) + '\n')
    print('rows=%d -> %s' % (len(n.rows), out))


main()
