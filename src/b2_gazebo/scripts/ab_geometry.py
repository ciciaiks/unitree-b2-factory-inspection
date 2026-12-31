"""Static geometry for coverage_ab.world. Angles in radians, distances in metres."""
from math import atan2, sin, cos, pi, hypot
import numpy as np

TANKS = np.array([[-23.5,10.],[-14.5,10.],[-23.5,16.9],[-14.5,16.9]])
METERS = np.array([[15.02,9.85,1.83],[23.82,9.85,1.83]])
RADIUS = 3.45


def wrap(x):
    return atan2(sin(x),cos(x))


def route(task):
    """Sequence of (x,y,observed tank,turn sign,meter,phase)."""
    out = []
    def point(x,y,phase,meter=0):
        out.append((x,y,0,0,meter,phase))

    def arc(tank,start,end):
        sign = 1 if end>start else -1
        cx,cy = TANKS[tank-1]
        for a in np.radians(np.arange(start+sign*5,end+sign*2,sign*5)):
            out.append((cx+RADIUS*cos(a),cy+RADIUS*sin(a),tank,sign,0,'A'))

    if 'A' in task:
        point(-19,0,'transit')
        point(-19,10,'A')
        point(-20.05,10,'A')
        arc(1,0,90)
        arc(3,-90,-450)
        arc(1,90,360)
        point(-17.95,10,'A')
        arc(2,180,90)
        arc(4,-90,270)
        arc(2,90,-180)
        point(-19,10,'A')
        point(-19,0,'exit A')
    if 'B' in task:
        point(18,0,'transit')
        point(18,7,'B')
        point(16.5,7,'B')
        point(16.5,9.85,'B',1)
        point(16.5,12.5,'B')
        point(25.3,12.5,'B')
        point(25.3,9.85,'B',2)
        point(25.3,7,'B')
        point(18,7,'B')
        point(18,0,'exit B')
    point(0,0,'return')
    return out


def aim(pose,goal,time):
    x,y,heading = pose[:3]
    _,_,tank,sign,meter,_ = goal
    if meter:
        tx,ty,tz = METERS[meter-1]
        return wrap(atan2(ty-y,tx-x)-heading),-atan2(tz-1,hypot(ty-y,tx-x))
    if not tank:
        return 0., .33
    tx,ty = TANKS[tank-1]
    bearing = atan2(ty-y,tx-x)
    # A single mechanical head cycles through floor, lower and upper wall.
    phase = time % 2.1
    if phase < .75:
        return wrap(bearing-heading-sign*pi/4), pi/4
    return wrap(bearing-heading), (0. if phase < 1.28 else -.91)


def drive(pose,goal,speed):
    x,y,h = pose[:3]
    dx,dy = goal[0]-x,goal[1]-y
    a = wrap(atan2(dy,dx)-h)
    d = hypot(dx,dy)
    vmax = speed if goal[2] else min(.65, speed*1.55)
    v = min(vmax, d*1.55) if not goal[2] else min(vmax,d*2.65)
    return v*max(0.,1.-abs(a)/.82), max(-1.05,min(1.05,3.3*a)), d


def stamp(msg):
    t = msg.header.stamp
    return t.sec+1e-9*t.nanosec


def odom_pose(msg):
    pos,q = msg.pose.pose.position,msg.pose.pose.orientation
    return (pos.x,pos.y,atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)),pos.z)


def angles(msg):
    joints = dict(zip(msg.name,msg.position))
    return joints['head_pan'],joints['head_tilt']
