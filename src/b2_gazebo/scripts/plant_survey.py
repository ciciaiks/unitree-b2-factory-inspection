"""Per-frame measurements for the extra inspection areas and common roads."""
import numpy as np
from ab_observation import Survey, project
from plant_geometry import STOPS, OXYGEN, math_dist


def segment(a,b,count):
    t = (np.arange(count)+.5)/count
    return np.array(a)+(np.array(b)-a)*t[:,None]


class PlantSurvey(Survey):
    def __init__(self):
        super().__init__()
        self.pipe = segment((-14.95,-7.71,2.15),(-8.95,-7.71,2.15),60)
        self.roads = np.vstack((segment((-27,0,0),(27,0,0),270),
                                segment((0,-20,0),(0,20,0),200)))
        t = np.radians(np.arange(0,360,5))
        self.normals = np.column_stack((np.cos(t),np.sin(t)))
        self.shell = np.vstack([np.column_stack((c+1.73*self.normals,np.full(72,z)))
                                for c in OXYGEN for z in (1.12,3.8,6.84)])
        self.logged = {k:np.zeros(len(a),bool) for k,a in
                       [('pipe',self.pipe),('road',self.roads),('oxygen',self.shell)]}
        self.hits = dict.fromkeys(STOPS,0)
        self.phase = 'depart'
        self.last_floor = None
        self.last_floor_id = 0
        self.tank = 0

    def observe(self,pose,head,rgb,f):
        super().observe(pose,head,rgb,f)
        o,axes,h,v = self.optics

        def in_view(points,limit,margin=.96):
            uv,d = project(points,o,axes,f)
            return ((d>.06)&(np.abs(uv[:,0])<h*f*margin)&(np.abs(uv[:,1])<v*f*margin)
                    &(np.linalg.norm(points-o,axis=1)<limit))

        if self.tank>0 and head[1]>.61 and self.current[:self.floor_n].any():
            self.last_floor = pose[:2]
            self.last_floor_id = self.tank
        if abs(o[0])<1.3 or abs(o[1])<1.3:
            self.logged['road'] |= in_view(self.roads,3.25)
        if -18.3<pose[0]<-7 and -6.3<pose[1]<-5.0:
            self.logged['pipe'] |= in_view(self.pipe,3.6)
        if self.tank<0:
            k = -self.tank-1
            sl = slice(216*k,216*k+216)
            facing = (self.normals@(o[:2]-OXYGEN[k]))>1.78
            self.logged['oxygen'][sl] |= in_view(self.shell[sl],7.)&np.tile(facing,3)
        if self.phase in STOPS:
            station,targets = STOPS[self.phase]
            key = self.phase
            if self.hits[key]<3:
                inside = math_dist(pose,station)<.10 and in_view(np.array(targets),4.,.87).all()
                self.hits[key] = self.hits[key]+1 if inside else 0

    def results(self):
        pct = {k:round(100*m.mean(),2) for k,m in self.logged.items()}
        pct['stations'] = {key:n>=3 for key,n in self.hits.items()}
        pct['oxygen_by_tank'] = [round(100*m.mean(),2)
                                for m in self.logged['oxygen'].reshape(2,-1)]
        # Only the compact sampled lines are needed for the live display.
        pct['lines'] = {k:np.packbits(m).tobytes().hex() for k,m in self.logged.items()}
        return pct
