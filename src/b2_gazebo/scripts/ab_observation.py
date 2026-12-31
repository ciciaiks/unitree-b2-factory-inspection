"""Measurement from stamped RGB frames, odometry and measured joint positions."""
from math import cos, sin, pi
import numpy as np
from ab_geometry import METERS, TANKS


def camera(pose, head):
    x,y,yaw,z = pose
    a,b = yaw+head[0],head[1]
    forward = np.array([cos(a)*cos(b),sin(a)*cos(b),-sin(b)])
    right = np.array([sin(a),-cos(a),0.])
    down = np.cross(forward,right)
    return np.array([x,y,z+.495])+.115*forward, np.array([right,down,forward])


def project(points, origin, axes, f):
    vec = points-origin
    depth = (vec*axes[2]).sum(axis=1)
    pixels = (vec @ axes[:2].T)*(f/np.maximum(.001,depth))[:,None]
    return pixels,depth


def decode(image,origin,axes,f,meter):
    """Read the simulated luminous seven-segment panel, no expected value lookup."""
    center = METERS[meter]
    if not 1.10 < origin[0]-center[0] < 1.85 or abs(origin[1]-center[1])>.24:
        return None
    h,w = image.shape[:2]
    if (center-origin)@axes[2]<1 or axes[2,0]>-.75:
        return None
    segments = [(0,1),(1,.5),(1,-.5),(0,-1),(-1,-.5),(-1,.5),(0,0)]
    pts = [center+[0,i*.145+y*.047,z*.099] for i in (-1,0,1) for y,z in segments]
    uv,_ = project(np.array(pts),origin,axes,f)
    uv = np.rint(uv+[w/2,h/2]).astype(int)
    if np.any(uv<4) or np.any(uv>=[w-4,h-4]):
        return None
    digits = ['abcdef','bc','abdeg','abcdg','bcfg','acdfg','acdefg','abc','abcdefg','abcdfg']
    value = ''
    for digit in uv.reshape(3,7,2):
        bits = ''
        for name,(x,y) in zip('abcdefg',digit):
            rgb = image[y-3:y+4,x-3:x+4].astype(float)
            if np.count_nonzero((rgb[:,:,1]>140)&(rgb[:,:,1]>rgb[:,:,0]+65))>=9:
                bits += name
        if bits not in digits:
            return None
        value += str(digits.index(bits))
    return value


class Survey:
    def __init__(self):
        xx,yy = np.meshgrid(np.arange(-27.8,-8,.15),np.arange(5.75,21.25,.15))
        p = np.column_stack((xx.ravel(),yy.ravel()))
        dist = np.linalg.norm(p[:,None]-TANKS,axis=2).min(axis=1)
        p = p[(dist>2.50)&(dist<=3.5)]
        self.floor = np.column_stack((p,np.zeros(len(p))))
        az = np.radians(np.arange(0,360,5))
        normal = np.column_stack((np.cos(az),np.sin(az)))
        rings = [np.column_stack((c+2.34*normal,np.full(len(az),z)))
                 for z in np.r_[np.linspace(.49,1.92,9),np.linspace(2.08,6.29,23)] for c in TANKS]
        self.points = np.vstack([self.floor,*rings])
        self.ids = np.linalg.norm(self.points[:,None,:2]-TANKS,axis=2).argmin(axis=1)
        self.floor_n = len(self.floor)
        self.low_n = self.floor_n+9*4*len(az)
        self.seen = np.zeros(len(self.points),bool)
        self.current = np.zeros_like(self.seen)
        self.readings = ['','']
        self.samples = [[],[]]
        self.frames = 0
        self.optics = None

    def observe(self,pose,head,rgb,f):
        origin,axes = camera(pose,head)
        h,w = rgb.shape[:2]
        self.optics = origin,axes,w/(2*f),h/(2*f)
        self.frames += 1
        self.current[:] = False
        if origin[0]>8:
            for i in range(2):
                if self.readings[i]:
                    continue
                value = decode(rgb,origin,axes,f,i)
                self.samples[i] = (self.samples[i]+[value])[-3:]
                if value and self.samples[i]==[value]*3:
                    self.readings[i] = value
        if not (-28 < origin[0] < -8 and 5.6 < origin[1] < 21.3):
            return
        uv,depth = project(self.points,origin,axes,f)
        idx = np.flatnonzero((depth>.06)&(np.abs(uv[:,0])<w*.49)&(np.abs(uv[:,1])<h*.49))
        delta = self.points[idx]-origin
        isfloor = idx<self.floor_n
        nearest = self.ids[idx]
        n = (self.points[idx,:2]-TANKS[nearest])/2.34
        incidence = -(n*delta[:,:2]).sum(axis=1)
        range2 = (delta**2).sum(axis=1)
        # Ground: a 5 cm patch should span >= 5 px at the working resolution.
        # Wall: geometric coverage only. No claim of small-defect recognition.
        ok = np.where(isfloor,f*.05*origin[2]>=5*range2,(incidence>.03)&(range2<=7.0**2))
        for k,c in enumerate(TANKS):
            v = delta[:,:2]
            along = ((c-origin[:2])*v).sum(axis=1)/np.maximum(1e-9,(v*v).sum(axis=1))
            def gap(t):
                return ((origin[:2]-c+t[:,None]*v)**2).sum(axis=1)
            ok &= ((nearest==k)&~isfloor)|(gap(along.clip(0,1))>=2.34**2-1e-8)
            ok &= ~isfloor|(gap(along.clip(1-.42/origin[2],1))>=2.50**2)
        self.current[idx[ok]] = True
        self.seen |= self.current

    def percentages(self):
        return [round(100*m.mean(),2) for m in np.split(self.seen,[self.floor_n,self.low_n])]
