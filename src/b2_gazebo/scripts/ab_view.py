#!/usr/bin/env python3
"""Live RViz layer. All positioned geometry is in the Gazebo odometry frame."""
import json
import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Point,TransformStamped
from visualization_msgs.msg import Marker as M, MarkerArray
from sensor_msgs.msg import Image, PointCloud2, PointField
from std_msgs.msg import ColorRGBA, String, UInt8MultiArray
from tf2_ros import TransformBroadcaster
from ab_geometry import TANKS, METERS, route
from ab_observation import Survey


def color(code,alpha=1.):
    r,g,b = bytes.fromhex(code)
    return ColorRGBA(r=r/255,g=g/255,b=b/255,a=float(alpha))


def point(p):
    return Point(x=float(p[0]),y=float(p[1]),z=float(p[2]))


class View(Node):
    def __init__(self):
        super().__init__('ab_view')
        self.pub = self.create_publisher(MarkerArray,'/coverage/markers',2)
        self.cloud = self.create_publisher(PointCloud2,'/coverage/live_rgb',1)
        self.tf = TransformBroadcaster(self)
        self.survey = Survey()
        self.data = self.rgb = None
        self.samples = np.zeros(len(self.survey.points),np.uint8)
        self.create_subscription(String,'/coverage/status',self.status,2)
        self.create_subscription(UInt8MultiArray,'/coverage/samples',self.mask,2)
        self.create_subscription(Image,'/inspection/image_raw',self.camera,qos_profile_sensor_data)
        self.create_timer(.4,self.render)
        self.create_timer(.09,self.focus)
        self.area = 'A'
        self.old_count = 0

    def status(self,msg):
        self.data = json.loads(msg.data)
        if self.data['phase']=='B' or self.data['task']=='B' or self.data['xyz'][0]>6:
            self.area = 'B'
        elif self.data['phase']=='A':
            self.area = 'A'

    def camera(self,msg):
        self.rgb = msg

    def mask(self,msg):
        self.samples = np.frombuffer(msg.data,np.uint8)

    def focus(self):
        t = TransformStamped()
        t.header.frame_id = 'odom'
        t.header.stamp = self.get_clock().now().to_msg()
        t.child_frame_id = 'inspection_view'
        t.transform.rotation.w = 1.
        t.transform.translation.x = -11.5 if self.area=='A' else 24.5
        t.transform.translation.y = 12.3
        self.tf.sendTransform(t)

    def marker(self,kind,xyz,size,code,alpha=1.):
        m = M()
        m.header.frame_id = 'odom'
        m.type,m.id,m.ns = kind,len(self.items),'survey'
        m.pose.position = point(xyz)
        m.pose.orientation.w = 1.
        m.scale.x,m.scale.y,m.scale.z = map(float,size)
        m.color = color(code,alpha)
        self.items.append(m)
        return m

    def box(self,x,y,w,h,c,z=-.35):
        self.marker(M.CUBE,(x,y,z),(w,h,.03),c)

    def text(self,x,y,s,size=.48,c='e4f0fc',z=3.):
        m = self.marker(M.TEXT_VIEW_FACING,(x,y,z),(.01,.01,size),c)
        m.text = s

    def line(self,pts,c,width=.05,opacity=1.):
        m = self.marker(M.LINE_STRIP,(0,0,0),(width,0,0),c,opacity)
        m.points = list(map(point,pts))

    def preview(self,x,y,step=.05):
        msg = self.rgb
        if msg is None:
            return
        rgb = np.frombuffer(msg.data,np.uint8).reshape(msg.height,msg.step)[:,:3*msg.width].reshape(msg.height,msg.width,3)
        rgb = rgb[::4,::4]
        if msg.encoding=='bgr8':
            rgb = rgb[:,:,::-1]
        h,w = rgb.shape[:2]
        p = np.zeros((h,w,4),np.float32)
        p[:,:,0] = x + (np.arange(w)-w/2)*step
        p[:,:,1] = y - (np.arange(h)[:,None]-h/2)*step
        p[:,:,2] = .2
        p.view(np.uint8).reshape(h,w,16)[:,:,12:15] = rgb[:,:,::-1]
        cloud = PointCloud2()
        cloud.header.frame_id = 'odom'
        cloud.header.stamp = msg.header.stamp
        cloud.height,cloud.width = h,w
        cloud.fields = [PointField(name=name,offset=4*i,datatype=PointField.FLOAT32,count=1)
                        for i,name in enumerate(['x','y','z','rgb'])]
        cloud.point_step,cloud.row_step = 16,16*w
        cloud.is_dense = True
        cloud.data = p.tobytes()
        self.cloud.publish(cloud)

    def render(self):
        d = self.data
        if d is None:
            return
        self.items = []
        a = self.area=='A'
        center = -18 if a else 18
        panel = center+18.2
        green,amber,blue = '28dfb3','e79447','699fff'
        s = self.survey
        self.box(center,12.3,22.6,21.1,'17273a',-.55)
        self.box(panel,12.3,12.9,21.1,'192b40',-.55)
        self.text(center,22.13,'A   /   ACID STORAGE' if a else 'B   /   SUBSTATION',.66)
        if a:
            for x in [-28,-8]:
                self.box(x,13.45,.20,15.95,'7b94ad')
            self.box(-18,21.4,20.2,.20,'7b94ad')
            for x,w in [(-24.5,7),(-12.5,9)]:
                self.box(x,5.5,w,.2,'7b94ad')
            for i,(x,y) in enumerate(TANKS):
                self.marker(M.CYLINDER,(x,y,-.12),(4.98,4.98,.08),'304860')
                self.text(x,y+.4,'T0'+str(i+1),.66)
                inside = (s.ids==i)&(np.arange(len(s.ids))<s.floor_n)
                self.text(x,y-.47,'%.1f%%'%(100*(self.samples[inside]>0).mean()),.54,green)
                # Ring colors represent the fraction observed in each wall azimuth bin.
                wall = self.samples[s.floor_n:].reshape(32,4,72)[:,i,:]
                for level,band in enumerate([wall[:9],wall[9:]]):
                    m = self.marker(M.SPHERE_LIST,(0,0,0),(.18,.18,.05),green)
                    r = 2.28-level*.27
                    m.points = [point((x+r*math.cos(b),y+r*math.sin(b),.07)) for b in np.arange(72)*math.pi/36]
                    m.colors = [color(green if v>.94 else amber if v>.01 else '566d83') for v in (band>0).mean(axis=0)]
            for val,c in enumerate(['905c3e','26b49f','fff89d']):
                m = self.marker(M.CUBE_LIST,(0,0,0),(.149,.149,.025),c)
                m.points = list(map(point,s.floor[self.samples[:s.floor_n]==val]))
            self.text(center,3.14,'Ground    /    outer ring: low wall    /    inner ring: upper wall',.43)
        else:
            for x in (8,28):
                self.box(x,12.45,.18,12.9,'7b94ad')
            self.box(18,18.9,20,.18,'7b94ad')
            for x in (12,24):
                self.box(x,6,8,.18,'7b94ad')
            self.box(21.6,15.62,9.4,4.4,'304860')
            self.text(21.6,15.62,'RELAY HOUSE',.55)
            for i,x in enumerate([13,21.8]):
                self.box(x,9.85,4.6,3.56,'304860')
                self.text(x,10.28,'M0'+str(i+1),.54)
                self.text(x,9.4,d['meters'][i] or '---',.78,green)
                self.box(x+2,9.85,.18,.62,amber,.1)
            self.text(center,3.14,'Meter validation   /   3 matching camera frames',.46)
        pts = route(d['task'])
        for completed,c in [(False,'7086a0'),(True,blue)]:
            p = [(*v[:2],.13) for i,v in enumerate(pts)
                 if self.area in v[5] and (i<=d['index'] if completed else i>=d['index']-1)]
            if len(p)>1:
                self.line(p,c,.085)
        x,y,heading,z = d['xyz']
        if abs(x-center)<11 and 1.8<y<22:
            o,basis,h,v = d['camera']
            o = np.array(o)
            r,b,f = np.array(basis)
            corners = [o+2.25*(f+i*h*r+j*v*b) for i,j in [(-1,-1),(1,-1),(1,1),(-1,1)]]
            for p in corners:
                self.line([o,p],'ffcf59',.042)
            self.line(corners+[corners[0]],'ffcf59',.04)
            self.line([(*o[:2],2.),(*(o+2.25*f)[:2],2.)],'fff08c',.065)
            circle = [(x+.72*math.cos(t),y+.72*math.sin(t),.21) for t in np.linspace(0,2*math.pi,45)]
            self.line(circle,'ffffff',.05)
        self.text(panel,21.98,'B2    /    INSPECTION',.64)
        self.text(panel,21.05,'RGB    %04d    /    %s'%(d['frames'],d['phase'].upper()),.46,green if d['fresh'] else amber)
        self.preview(panel,16.96)
        pan,tilt = np.degrees(d['head'])
        self.text(panel,13.03,'PAN  %+04.0f     /     TILT  %+04.0f deg'%(pan,-tilt),.45,'adc3db')
        for i,(label,n) in enumerate(zip(['A   Ground','A   Lower wall','A   Upper wall','B   Meters'],
                                         d['pct']+[50*sum(map(bool,d['meters']))])):
            y0 = 11.78-i*1.8
            self.text(panel-2.82,y0,label,.5)
            self.text(panel+4.1,y0,'%.1f%%'%n,.54,green)
            self.box(panel,y0-.63,11,.16,'354b64')
            if n:
                self.box(panel-5.5+n*.055,y0-.63,n*.11,.16,green,-.24)
        self.text(panel,4.34,'M01 = '+(d['meters'][0] or '---')+'   /   M02 = '+(d['meters'][1] or '---'),.53,'ffcf59')
        self.text(panel,3.02,'%.1f m    /    %.1f s'%(d['distance'],d['seconds']),.55)
        self.publish_markers()

    def publish_markers(self):
        count = len(self.items)
        for i in range(count,self.old_count):
            m = M(ns='survey',id=i,action=M.DELETE)
            m.header.frame_id = 'odom'
            self.items.append(m)
        self.old_count = count
        self.pub.publish(MarkerArray(markers=self.items))


if __name__ == '__main__':
    rclpy.init()
    try:
        rclpy.spin(View())
    except KeyboardInterrupt:
        pass
