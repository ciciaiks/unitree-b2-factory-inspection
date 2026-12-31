#!/usr/bin/env python3
"""Gazebo-only tracking of the surveyed static routes. Uses the existing bumper."""
from collections import deque
import json
import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState, Image, CameraInfo
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String, Float64MultiArray, UInt8MultiArray
from ab_geometry import angles, aim, drive, odom_pose, route, stamp
from ab_observation import Survey
from ab_geometry import wrap
from plant_geometry import DOCK, STOPS, parked, plant_aim, plant_route, math_dist
from plant_survey import PlantSurvey
from plant_archive import PlantArchive


class Patrol(Node):
    def __init__(self):
        super().__init__('ab_patrol')
        self.task = self.declare_parameter('task','AB').value
        self.speed = min(.50,max(.12,self.declare_parameter('speed',.40).value))
        if self.task not in ('A','B','AB','FULL'):
            raise ValueError('task must be A, B, AB or FULL')
        self.full = self.task=='FULL'
        record_dir = self.declare_parameter('record_dir','').value
        self.archive = PlantArchive(record_dir) if self.full and record_dir else None
        if self.archive:
            self.get_logger().info(f'Patrol evidence in {self.archive.path}')
        self.path = plant_route() if self.full else route(self.task)
        self.poses,self.joints = deque(maxlen=240),deque(maxlen=140)
        self.survey = PlantSurvey() if self.full else Survey()
        self.dock_since = None
        self.docked = False
        self.last_frame_stamp = -1.
        self.index = 0
        self.focal = self.start = self.hold = self.last_image = None
        self.target = np.zeros(2)
        self.distance = 0.
        self.last_xy = None
        self.previous = ''
        self.completed_at = None
        self.last_log = 0
        self.create_subscription(Odometry,'/odom',self.odom,qos_profile_sensor_data)
        self.create_subscription(JointState,'/joint_states',self.joint,qos_profile_sensor_data)
        self.create_subscription(CameraInfo,'/inspection/camera_info',self.info,qos_profile_sensor_data)
        self.create_subscription(Image,'/inspection/image_raw',self.frame,qos_profile_sensor_data)
        self.cmd = self.create_publisher(Twist,'/cmd_vel',3)
        self.servo = self.create_publisher(Float64MultiArray,'/gimbal_controller/commands',3)
        self.status = self.create_publisher(String,'/coverage/status',2)
        self.mask = self.create_publisher(UInt8MultiArray,'/coverage/samples',2)
        self.create_timer(.05,self.control)
        self.create_timer(.33,self.publish_state)

    def now(self):
        return self.get_clock().now().nanoseconds/1e9

    def odom(self,msg):
        pose = odom_pose(msg)
        self.poses.append((stamp(msg),pose))
        if self.last_xy is not None:
            self.distance += math.dist(self.last_xy,pose[:2])
        self.last_xy = pose[:2]

    def joint(self,msg):
        if 'head_pan' in msg.name and 'head_tilt' in msg.name:
            self.joints.append((stamp(msg),angles(msg)))

    def info(self,msg):
        self.focal = msg.k[0]

    def frame(self,msg):
        if self.docked:
            # Freeze the mission counters while RViz continues to show live RGB.
            self.last_image = stamp(msg)
            return
        if not self.poses or not self.joints or not self.focal or msg.encoding not in ('rgb8','bgr8'):
            return
        t = stamp(msg)
        if t<=self.last_frame_stamp:
            return
        data = []
        for queue in (self.poses,self.joints):
            ts,v = min(queue,key=lambda x:abs(x[0]-t))
            if abs(ts-t)>.095:
                return
            data.append(v)
        rgb = np.frombuffer(msg.data,dtype=np.uint8).reshape(msg.height,msg.step)[:,:3*msg.width].reshape(msg.height,msg.width,3)
        if msg.encoding=='bgr8':
            rgb = rgb[:,:,::-1]
        if self.full and self.index<len(self.path):
            goal = self.path[self.index]
            self.survey.phase,self.survey.tank = goal[5],goal[2]
        self.survey.observe(*data,rgb,self.focal)
        if self.archive:
            try:
                self.archive.frame(self.survey,rgb,data[1],t)
            except OSError as err:
                self.get_logger().error(f'Cannot save inspection evidence, recording stopped: {err}')
                self.archive = None
        self.last_frame_stamp = t
        self.last_image = t

    def control(self):
        now = self.now()
        msg = Twist()
        if (self.index==len(self.path) or self.last_image is None or now-self.last_image>1.
                or now-self.poses[-1][0]>.3 or now-self.joints[-1][0]>.3):
            self.cmd.publish(msg)
            return
        if self.start is None:
            self.start = now
        pose,goal = self.poses[-1][1],self.path[self.index]
        request = (plant_aim if self.full else aim)(pose,goal,now-self.start)
        if self.full and goal[2]>0:
            s = self.survey
            if s.last_floor_id!=goal[2] or math_dist(pose,s.last_floor)>.83:
                request = aim(pose,goal,0)
        self.target += np.clip(request-self.target,-.20,.20)
        self.servo.publish(Float64MultiArray(data=self.target.tolist()))
        v,w,d = drive(pose,goal,self.speed)
        if now-self.start<8:
            self.cmd.publish(msg)
            return
        if self.full and goal[5]=='dock':
            if d>.05:
                msg.linear.x = float(min(.18,v))
                msg.angular.z = float(w)
                self.dock_since = None
            elif not parked(pose):
                msg.angular.z = float(np.clip(2.5*wrap(DOCK[2]-pose[2]),-.65,.65))
                self.dock_since = None
            else:
                if self.dock_since is None:
                    self.dock_since = now
                if now-self.dock_since>=2.:
                    self.docked = True
                    self.index += 1
            self.cmd.publish(msg)
            return
        if d < (.20 if goal[2] else .075):
            if self.full and goal[5] in STOPS:
                if self.hold is None:
                    self.hold = now
                if now-self.hold<1.3 or (self.survey.hits[goal[5]]<3 and now-self.hold<12):
                    self.cmd.publish(msg)
                    return
                self.hold = None
            if goal[4]:
                if self.hold is None:
                    self.hold = now
                if now-self.hold < 4 or (not self.survey.readings[goal[4]-1] and now-self.hold<12):
                    self.cmd.publish(msg)
                    return
                self.hold = None
            self.index += 1
        else:
            msg.linear.x = float(v)
            msg.angular.z = float(w)
        self.cmd.publish(msg)

    def publish_state(self):
        now = self.now()
        if not self.poses or self.survey.optics is None:
            if now-self.last_log>5:
                self.get_logger().info('Waiting for joint feedback, odometry, CameraInfo and RGB')
                self.last_log = now
            return
        s = self.survey
        o,axes,h,v = s.optics
        phase = 'DONE' if self.index==len(self.path) else self.path[self.index][5]
        if phase=='DONE' and self.completed_at is None:
            self.completed_at = now
        floor_pct = [round(100*s.seen[:s.floor_n][s.ids[:s.floor_n]==k].mean(),2)
                     for k in range(4)]
        data = dict(task=self.task,phase=phase,index=self.index,total=len(self.path),xyz=self.poses[-1][1],
                    head=self.joints[-1][1],camera=[o.tolist(),axes.tolist(),h,v],frames=s.frames,
                    pct=s.percentages(),meters=s.readings,distance=round(self.distance,2),
                    ground_by_tank=floor_pct,
                    seconds=round((self.completed_at or now)-(self.start or now),1),
                    fresh=now-self.last_image<1.)
        if self.full:
            data.update(s.results(),docked=self.docked,
                        image_stamp=self.last_frame_stamp,
                        dock_error=round(math_dist(self.poses[-1][1],DOCK),3))
        if self.archive:
            try:
                self.archive.status(data)
            except OSError as err:
                self.get_logger().error(f'Cannot save patrol log, recording stopped: {err}')
                self.archive = None
        self.status.publish(String(data=json.dumps(data)))
        self.mask.publish(UInt8MultiArray(data=(s.seen.astype(np.uint8)+s.current).tobytes()))
        if phase!=self.previous or (not self.docked and now-self.last_log>5):
            self.previous = phase
            self.last_log = now
            self.get_logger().info(json.dumps({k:v for k,v in data.items() if k not in ('camera','lines')}))


def main():
    rclpy.init()
    node = Patrol()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.cmd.publish(Twist())
            rclpy.shutdown()
        node.destroy_node()


if __name__ == '__main__':
    main()
