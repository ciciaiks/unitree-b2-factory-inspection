#!/usr/bin/env python3
"""测量：1) 起步响应延迟  2) 步频  3) 支撑脚是否在世界系静止  4) 停下是否保持姿态"""
import math
import time
import rclpy
from rclpy.node import Node
import tf2_ros
from std_msgs.msg import Float64MultiArray
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState

t_cmd = None
t_move = None
foot = []
cmd_vals = []
phase_start = None


class S(Node):
    def __init__(self):
        super().__init__('resp')
        self.buf = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buf, self)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Float64MultiArray,
                                 '/forward_position_controller/commands', self.c, 10)
        self.q = {}

    def c(self, m):
        global t_move
        if len(m.data) >= 12:
            cmd_vals.append((time.time(), list(m.data)))

    def sample(self):
        try:
            tr = self.buf.lookup_transform('odom', 'FL_foot', rclpy.time.Time())
            foot.append((time.time(), tr.transform.translation.x, tr.transform.translation.z))
        except Exception:
            pass


rclpy.init()
n = S()
t0 = time.time()
while time.time() - t0 < 2:
    rclpy.spin_once(n, timeout_sec=0.05)

# 发布前进指令
tw = Twist()
tw.linear.x = 0.3
t_cmd = time.time()
for _ in range(3):
    n.pub.publish(tw)
    rclpy.spin_once(n, timeout_sec=0.02)

# 采样 4 s
t0 = time.time()
while time.time() - t0 < 4.0:
    n.pub.publish(tw)          # 持续发布
    rclpy.spin_once(n, timeout_sec=0.01)
    n.sample()
    time.sleep(0.02)

# 停指令
stop = Twist()
for _ in range(5):
    n.pub.publish(stop)
    rclpy.spin_once(n, timeout_sec=0.02)

# 停下后再采 3 s，看姿态是否保持
foot_after = []
t0 = time.time()
while time.time() - t0 < 3.0:
    rclpy.spin_once(n, timeout_sec=0.01)
    try:
        tr = n.buf.lookup_transform('odom', 'FL_foot', rclpy.time.Time())
        foot_after.append((tr.transform.translation.x, tr.transform.translation.z))
    except Exception:
        pass
rclpy.shutdown()

# 1) 响应延迟：第一条命令到第一次关节目标变化
if cmd_vals:
    base = cmd_vals[0][1]
    t_first = None
    for t, v in cmd_vals:
        if any(abs(a - b) > 0.02 for a, b in zip(v, base)):
            t_first = t
            break
    if t_first:
        print('起步延迟: %.2f s' % (t_first - cmd_vals[0][0]))
    else:
        print('起步延迟: 未检测到变化')

# 2) 步频：用 FL_thigh 过零次数估计
if len(cmd_vals) > 20:
    th = [v[1] for _, v in cmd_vals]
    lo, hi = min(th), max(th)
    mid = (lo + hi) / 2
    if hi - lo > 0.03:
        crossings = sum(1 for i in range(1, len(th))
                        if (th[i - 1] - mid) * (th[i] - mid) < 0)
        dur = cmd_vals[-1][0] - cmd_vals[0][0]
        print('步频估计: %.2f Hz（幅值 %.2f rad）' % (crossings / 2.0 / dur, hi - lo))

# 3) 支撑脚世界静止性：z 低于 0.05 时 x 的变化
ground = [(t, x) for t, x, z in foot if z < 0.05]
if len(ground) > 10:
    dx = ground[-1][1] - ground[0][1]
    dur = ground[-1][0] - ground[0][0]
    print('着地期间足端世界位移: %.3f m / %.1f s（越小越好）' % (dx, dur))

# 4) 停下后是否保持
if foot_after:
    xs = [p[0] for p in foot_after]
    zs = [p[1] for p in foot_after]
    print('停下后 FL 足端: x %.3f..%.3f  z %.3f..%.3f（应几乎不变）'
          % (min(xs), max(xs), min(zs), max(zs)))
