#!/usr/bin/env python3
"""由 /scan + FAST-LIO 里程计生成 2D 占用栅格（高度带已在适配器里压好）。

订阅：
  /scan        LaserScan（lidar_link 系）
  /Odometry    nav_msgs/Odometry（camera_init -> body，FAST-LIO 输出）
发布：
  /lio_map     nav_msgs/OccupancyGrid
服务：
  /save_lio_map  std_srvs/Trigger  → 保存 PGM + YAML
"""

import math
import os
import time

import numpy as np
import rclpy
from rclpy.node import Node

from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry, OccupancyGrid
from std_srvs.srv import Trigger


class B2LioMap(Node):
    def __init__(self):
        super().__init__('b2_lio_map')

        self.res = float(self.declare_parameter('resolution', 0.10).value)
        self.xmin = float(self.declare_parameter('xmin', -31.5).value)
        self.xmax = float(self.declare_parameter('xmax', 31.5).value)
        self.ymin = float(self.declare_parameter('ymin', -23.5).value)
        self.ymax = float(self.declare_parameter('ymax', 23.5).value)
        self.offset_x = float(self.declare_parameter('lidar_offset_x', 0.34218).value)
        self.offset_y = float(self.declare_parameter('lidar_offset_y', 0.0).value)
        self.odom_topic = str(self.declare_parameter('odom_topic', '/Odometry').value)
        self.scan_topic = str(self.declare_parameter('scan_topic', '/scan').value)
        self.map_dir = str(self.declare_parameter('map_dir', os.path.expanduser('~/b2_ws/maps')).value)
        self.map_name = str(self.declare_parameter('map_name', 'factory_map_lio').value)
        self.save_on_shutdown = bool(self.declare_parameter('save_on_shutdown', True).value)

        self.W = int(round((self.xmax - self.xmin) / self.res))
        self.H = int(round((self.ymax - self.ymin) / self.res))
        self.grid = np.zeros((self.H, self.W), dtype=np.int8)  # 0 unknown 1 free 2 occ 3?? 
        self.occ = np.zeros((self.H, self.W), dtype=bool)
        self.free = np.zeros((self.H, self.W), dtype=bool)

        self.ox = 0.0
        self.oy = 0.0
        self.oyaw = 0.0
        self.have_odom = False
        self.odom_time = 0.0
        self.scans = 0

        self.create_subscription(LaserScan, self.scan_topic, self.on_scan, 10)
        self.create_subscription(Odometry, self.odom_topic, self.on_odom, 20)
        self.pub = self.create_publisher(OccupancyGrid, '/lio_map', 1)
        self.srv = self.create_service(Trigger, '/save_lio_map', self.on_save)
        self.create_timer(2.0, self.publish_map)

    # ---------------- 回调 ----------------
    def on_odom(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.ox, self.oy = p.x, p.y
        self.oyaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                               1 - 2 * (q.y * q.y + q.z * q.z))
        self.have_odom = True

    def on_scan(self, msg: LaserScan):
        if not self.have_odom:
            return
        self.scans += 1
        ranges = np.array(msg.ranges, dtype=np.float32)
        if ranges.size == 0:
            return
        ang = msg.angle_min + np.arange(ranges.size) * msg.angle_increment

        finite = np.isfinite(ranges) & (ranges > msg.range_min) & (ranges < msg.range_max)
        if not finite.any():
            return

        # 取每隔 2 个波束，降低计算量
        idx = np.nonzero(finite)[0][::2]
        rng = ranges[idx]
        a = ang[idx]

        c, s = math.cos(self.oyaw), math.sin(self.oyaw)
        # 传感器原点（camera_init 系）
        sx = self.ox + c * self.offset_x - s * self.offset_y
        sy = self.oy + s * self.offset_x + c * self.offset_y
        # 射线世界角
        wa = a + self.oyaw
        ex = sx + rng * np.cos(wa)
        ey = sy + rng * np.sin(wa)

        # --- 空闲：沿每条射线按 0.7*res 步长打点 ---
        step = self.res * 0.7
        nsteps = int(np.ceil(rng.max() / step)) + 1
        j = np.arange(nsteps)[:, None] * step
        mask = j <= rng[None, :]
        xs = np.broadcast_to(sx, (nsteps, rng.size)) + j * np.cos(wa)[None, :]
        ys = np.broadcast_to(sy, (nsteps, rng.size)) + j * np.sin(wa)[None, :]
        cc = ((xs - self.xmin) / self.res).astype(np.int32)
        rr = ((ys - self.ymin) / self.res).astype(np.int32)
        inside = (mask & (cc >= 0) & (cc < self.W) & (rr >= 0) & (rr < self.H))
        self.free[rr[inside], cc[inside]] = True

        # --- 占用：射线端点 ---
        ec = ((ex - self.xmin) / self.res).astype(np.int32)
        er = ((ey - self.ymin) / self.res).astype(np.int32)
        ok = (ec >= 0) & (ec < self.W) & (er >= 0) & (er < self.H)
        self.occ[er[ok], ec[ok]] = True
        # 端点不应同时算空闲
        self.free[er[ok], ec[ok]] = False

    # ---------------- 发布/保存 ----------------
    def build_msg(self):
        data = np.full((self.H, self.W), -1, dtype=np.int8)
        data[self.free] = 0
        data[self.occ] = 100
        m = OccupancyGrid()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'camera_init'
        m.info.resolution = self.res
        m.info.width = self.W
        m.info.height = self.H
        m.info.origin.position.x = self.xmin
        m.info.origin.position.y = self.ymin
        m.info.origin.position.z = 0.0
        m.info.origin.orientation.w = 1.0
        m.data = data.ravel().tolist()
        return m

    def publish_map(self):
        self.pub.publish(self.build_msg())

    def on_save(self, req, res):
        path = self.save_files()
        res.success = path is not None
        res.message = path or 'save failed'
        return res

    def save_files(self):
        try:
            os.makedirs(self.map_dir, exist_ok=True)
            # ROS map PGM: 0 = occupied, 254 = free, 205 = unknown，行序从 ymax 到 ymin
            img = np.full((self.H, self.W), 205, dtype=np.uint8)
            img[self.free] = 254
            img[self.occ] = 0
            img = np.flipud(img)
            pgm = os.path.join(self.map_dir, self.map_name + '.pgm')
            with open(pgm, 'wb') as f:
                f.write(b'P5\n')
                f.write(('%d %d\n' % (self.W, self.H)).encode())
                f.write(b'255\n')
                f.write(img.tobytes())
            yml = os.path.join(self.map_dir, self.map_name + '.yaml')
            with open(yml, 'w') as f:
                f.write('image: %s.pgm\n' % self.map_name)
                f.write('mode: trinary\n')
                f.write('resolution: %.4f\n' % self.res)
                f.write('origin: [%.3f, %.3f, 0.0]\n' % (self.xmin, self.ymin))
                f.write('negate: 0\n')
                f.write('occupied_thresh: 0.65\n')
                f.write('free_thresh: 0.196\n')
            msg = 'saved %s (%d scans)' % (pgm, self.scans)
            self.get_logger().info(msg)
            return msg
        except Exception as e:
            self.get_logger().error('save failed: %s' % e)
            return None


def main():
    rclpy.init()
    node = B2LioMap()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    if node.save_on_shutdown:
        node.save_files()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
