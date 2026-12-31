"""Gazebo-only mapping pass, no RGB service stops. Run in an isolated ROS domain."""
import math
import os
from pathlib import Path
import sys

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_srvs.srv import Trigger

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'src/b2_gazebo/scripts'))
from plant_geometry import plant_route, DOCK


class Tour(Node):
    def __init__(self):
        super().__init__('plant_lio_tour')
        if not self.get_parameter('use_sim_time').value or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
            raise RuntimeError('Isolated local Gazebo simulation required')
        self.path = [(-5.4,0,'access'),(-5.4,-4.1,'access'),(*DOCK[:2],'dock')]
        self.path.extend((g[0],g[1],g[5]) for g in plant_route())
        self.path += [(-5.4,-4.1,'return'),(-5.4,0,'return'),(0,0,'origin')]
        self.i = 0
        self.last = self.lio = self.start = None
        self.prev = -10
        self.pub = self.create_publisher(Twist,'/cmd_vel',10)
        self.create_subscription(Odometry,'/odom',self.control,qos_profile_sensor_data)
        self.create_subscription(Odometry,'/Odometry',self.estimate,qos_profile_sensor_data)
        self.savers = [self.create_client(Trigger,n) for n in ('/save_lio_map','/save_lio_pcd')]
        self.done = False

    def estimate(self,msg):
        self.lio = msg.pose.pose.position
        self.last = self.get_clock().now().nanoseconds/1e9

    def control(self,msg):
        now = self.get_clock().now().nanoseconds/1e9
        if self.done or now-self.prev < .045:
            return
        self.prev = now
        if now<=0 or self.last is None or now-self.last>2:
            self.pub.publish(Twist())
            return
        p,q = msg.pose.pose.position,msg.pose.pose.orientation
        if self.start is None:
            self.start = self.progress = now
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        x,y,phase = self.path[self.i]
        dx,dy = x-p.x,y-p.y
        d = math.hypot(dx,dy)
        if d < (.07 if self.i==len(self.path)-1 else .16):
            print(round(now-self.start,2), self.i,phase, *(round(v,3) for v in
                  (p.x,p.y,self.lio.x,self.lio.y)),flush=True)
            self.i += 1
            self.progress = now
            if self.i == len(self.path):
                self.pub.publish(Twist())
                self.done = True
            return
        if now-self.progress>105:
            self.pub.publish(Twist())
            raise RuntimeError(f'No progress at {phase} {self.i}: {p.x},{p.y}')
        err = math.atan2(math.sin(math.atan2(dy,dx)-yaw),math.cos(math.atan2(dy,dx)-yaw))
        cmd = Twist()
        cmd.angular.z = max(-.65,min(.65,2.6*err))
        if abs(err)<.42:
            cmd.linear.x = min(.58, 2.6*d)
        self.pub.publish(cmd)


def main():
    rclpy.init()
    node = Tour()
    try:
        while not node.done:
            rclpy.spin_once(node)
        for client in node.clients:
            if not client.wait_for_service(timeout_sec=10):
                raise RuntimeError('Missing map service')
            result = client.call_async(Trigger.Request())
            rclpy.spin_until_future_complete(node,result,timeout_sec=30)
            if not result.done() or not result.result().success:
                raise RuntimeError('Save failed')
            print(result.result().message, flush=True)
    finally:
        node.pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
