"""Fixed inspection circuit in coverage_plant.world. Coordinates in Gazebo metres."""
from math import atan2, hypot, cos, sin, pi
import numpy as np
from ab_geometry import route, wrap, aim

DOCK = (-5.4,-5.6,pi/2)
OXYGEN = np.array([[11.2,-9.],[11.2,-15.1]])
PUMPS = (-9.7,-12.5,-15.3)
D_BANK = (-15.4,-11.7,-8.)
C_BANK = (9.2,11.8,14.4)
# Each named subject has one inspection pose and one or more look-at points.
# A machine is only complete after all its targets enter the image.
STOPS = {}
for i,x in enumerate(PUMPS,1):
    STOPS['D-P'+str(i)] = ((x,-5.65),[(x-.38,-7.45,.8),(x+.55,-7.621,1.77)])
for i,x in enumerate(D_BANK,1):
    STOPS['D-V'+str(i)] = ((x,-17.0),[(x,-18.48,1.7)])
for i,x in enumerate(C_BANK,1):
    STOPS['C-V'+str(i)] = ((x,-18.15),[(x,-19.5,1.75)])
for i,side in enumerate((1,-1),1):
    # Aim above the solid casing so the four compressor heads are in frame too.
    casing = [(x,-12.+side*1.625,1.24) for x in (22.6,24.8)]
    heads = [(22.4+.84*j,-12.+side*1.81,1.98) for j in range(4)]
    STOPS['C-M'+str(i)] = ((23.7,-12.),casing+heads)
for i,(x,y) in enumerate(OXYGEN,1):
    STOPS['C-F'+str(i)] = ((x+3.05,y),[(x+1.95,y,.85),(x+1.95,y,1.12)])


def plant_route():
    # Same six fields as ab_geometry. Negative tank IDs denote oxygen vessels.
    steps = []
    def go(x,y,phase):
        steps.append((x,y,0,0,0,phase))

    def inspect(name):
        go(*STOPS[name][0],name)

    def circle(i,start,end):
        x,y = OXYGEN[i-1]
        for a in np.radians(np.arange(start+5,end+1,5)):
            steps.append((x+3.05*cos(a),y+3.05*sin(a),-i,1,0,'C-ring'))

    go(-5.4,-4.1,'depart')
    go(-7.6,-4.1,'D')
    go(-7.6,-5.65,'D')
    for name in ('D-P1','D-P2','D-P3'):
        inspect(name)
    go(-17.9,-5.65,'D-pipe')
    go(-17.9,-17.,'D')
    for name in ('D-V1','D-V2','D-V3'):
        inspect(name)
    go(-8.,-12.05,'D')
    go(0,-12.05,'road')
    go(0,-20.3,'road')
    go(0,0,'road')
    go(6.2,0.,'road')
    go(6.2,-12.05,'C')
    go(11.2,-12.05,'C')
    circle(1,-90,0)
    inspect('C-F1')
    circle(1,0,270)
    circle(2,90,270)
    inspect('C-V1')
    inspect('C-V2')
    inspect('C-V3')
    go(11.2,-18.15,'C')
    circle(2,270,360)
    inspect('C-F2')
    circle(2,360,450)
    go(15.4,-12.,'C')
    inspect('C-M1')
    inspect('C-M2')
    go(15.4,-12.,'C')
    go(15.4,0.,'C')
    go(27.,0.,'road')
    steps.extend(route('B')[:-1])
    go(0.,0.,'road')
    go(0.,20.3,'road')
    go(0.,0.,'road')
    steps.extend(route('A')[:-1])
    go(-27.,0.,'road')
    go(-5.4,0.,'road')
    go(-5.4,-4.1,'approach')
    go(*DOCK[:2],'dock')
    return steps


def look_at(pose,target):
    x,y,h,z = pose
    tx,ty,tz = target
    return wrap(atan2(ty-y,tx-x)-h),-atan2(tz-z-.495,hypot(tx-x,ty-y))


def plant_aim(pose,goal,time):
    x,y,h = pose[:3]
    tank,phase = goal[2],goal[5]
    if phase in STOPS:
        _,points = STOPS[phase]
        if phase.startswith('D-P') and hypot(x-goal[0],y-goal[1])>.4:
            return look_at(pose,(min(-8.95,max(-14.95,x)),-7.71,2.15))
        return look_at(pose,np.mean(points,axis=0))
    if phase=='D-pipe':
        return look_at(pose,(-14.95,-7.71,2.15))
    if tank<0:
        ox,oy = OXYGEN[-tank-1]
        return look_at(pose,(ox,oy,1.15)) if time%1.8<.9 else (wrap(atan2(oy-y,ox-x)-h),-.93)
    if phase in ('road','transit','exit A','exit B'):
        return 0.,.55
    return aim(pose,goal,time)


def parked(pose):
    return math_dist(pose,DOCK)<.065 and abs(wrap(pose[2]-DOCK[2]))<.045


def math_dist(p,q):
    return hypot(p[0]-q[0],p[1]-q[1])
