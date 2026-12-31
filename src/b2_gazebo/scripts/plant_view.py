#!/usr/bin/env python3
"""Full site plan in odom coordinates with live camera and per-subject progress."""
import json
from pathlib import Path
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TransformStamped
from ab_view import View, M, point, color
from ab_geometry import TANKS
from plant_geometry import DOCK, STOPS, OXYGEN, plant_route
from plant_survey import PlantSurvey

GREEN, AMBER, BLUE, GREY = '38e3b5','ffb65b','77aaff','526c85'


class PlantView(View):
    def __init__(self):
        super().__init__()
        self.survey = PlantSurvey()
        self.path = [(*DOCK[:2],.16)]+[(*p[:2],.16) for p in plant_route()]
        pgm = Path(get_package_share_directory('b2_gazebo'))/'maps/coverage_plant.pgm'
        raw = np.frombuffer(pgm.read_bytes().split(b'255\n',1)[1],np.uint8)
        grid = np.flipud(raw.reshape(940,1260))
        # 25 cm display blocks. Navigation and tests retain the 5 cm grid.
        iy,ix = np.nonzero((grid.reshape(188,5,252,5)==0).any(axis=(1,3)))
        self.walls = [point((x,y,-.27)) for x,y in zip(ix*.25-31.375,iy*.25-23.375)]

    def status(self,msg):
        data = json.loads(msg.data)
        if data['task']=='FULL':
            self.data = data

    def focus(self):
        t = TransformStamped()
        t.header.frame_id = 'odom'
        t.header.stamp = self.get_clock().now().to_msg()
        t.child_frame_id = 'inspection_view'
        t.transform.rotation.w = 1.
        t.transform.translation.x = 11.5
        self.tf.sendTransform(t)

    def dots(self,points,values,width,shape=M.SPHERE_LIST,off=GREY):
        m = self.marker(shape,(0,0,0),(width,width,.045),GREEN)
        m.points = [point(p) for p in points]
        m.colors = [color(GREEN if v==1 else AMBER if v else off) for v in values]

    def layout(self,d):
        s = self.survey
        self.box(0,0,63,47,'16283b',-.6)
        self.marker(M.CUBE_LIST,(0,0,0),(.286,.286,.05),'354e66').points = self.walls
        for x,y,title in [(-18,22.43,'A  /  ACID'),(18,20.7,'B  /  SUBSTATION'),
                          (18,-22.1,'C  /  OXYGEN'),(-17,-22.1,'D  /  PUMPS')]:
            self.text(x,y,title,1.)
        self.text(-23,-13,'DEPOT',.85,'96b3cd')
        self.text(-13,-12.3,'PUMPS',.81,'96b3cd')
        self.text(21.6,15.6,'RELAY',.84,'96b3cd')
        self.text(22,-6.95,'COMPRESSORS',.8,'96b3cd')
        self.text(-5.4,-8.7,'DOCK',.88,'fce58d')
        self.box(*DOCK[:2],2.,2.2,'886835',-.1)
        self.line(self.path,'7990a7',.105)
        if d['index']:
            self.line(self.path[:d['index']+1],BLUE,.14)
        for i,x in enumerate((13,21.8)):
            self.text(x,10.53,'M0'+str(i+1),.8)
            self.text(x,9.17,d['meters'][i] or '---',1.05,GREEN)
        self.dots(s.floor,self.samples[:s.floor_n]>0,.15,M.CUBE_LIST,'945d3f')
        wall = self.samples[s.floor_n:].reshape(32,4,72)
        for i,(x,y) in enumerate(TANKS):
            self.text(x,y+.57,'T0'+str(i+1),.77)
            self.text(x,y-.52,'%.1f%%'%d['ground_by_tank'][i],.73,GREEN)
            for radius,band in ((2.28,wall[:9,i]),(1.96,wall[9:,i])):
                pts = [(x+radius*u,y+radius*v,.1) for u,v in s.normals]
                self.dots(pts,np.where(band.all(0),1,band.any(0)*2),.23)
        def mask(key):
            buf = np.frombuffer(bytes.fromhex(d['lines'][key]),np.uint8)
            return np.unpackbits(buf)[:len(s.logged[key])]
        for pts,key in ((s.roads,'road'),(s.pipe,'pipe')):
            self.dots(pts+[0.,0.,.24],mask(key),.24,M.CUBE_LIST)
        for i,(x,y) in enumerate(OXYGEN):
            band = mask('oxygen').reshape(2,3,72)[i]
            self.dots([(x+1.73*u,y+1.73*v,.1) for u,v in s.normals],
                      np.where(band.all(0),1,band.any(0)*2),.21)
            self.text(x,y,'O'+str(i+1),.82)
        for name,(_,subjects) in STOPS.items():
            x,y,_ = np.mean(subjects,axis=0)
            self.marker(M.SPHERE,(x,y,.36),(.65,.65,.1),GREEN if d['stations'][name] else AMBER)

    def frustum(self,d):
        o,axes,h,v = d['camera']
        o = np.array(o)
        r,b,f = np.array(axes)
        # Show a 3 m reference plane. Coverage is evaluated per target.
        corners = [o+3*(f+i*h*r+j*v*b) for i,j in ((-1,-1),(-1,1),(1,1),(1,-1))]
        for p in corners:
            self.line([o,p],'ffcf59',.085)
        self.line(corners+[corners[0]],'ffcf59',.08)
        x,y = d['xyz'][:2]
        self.line([(x+u,y+v,2.4) for u,v in np.vstack((self.survey.normals,[1,0]))],'ffffff',.1)

    def render(self):
        d = self.data
        if not d:
            return
        self.items = []
        self.layout(d)
        self.frustum(d)
        panel = 43.3
        self.box(panel,0,22.3,47,'1a2e45',-.6)
        self.text(panel,21.83,'B2    /    INSPECTION',1.15)
        phase = 'DOCKED' if d['docked'] else d['phase'].upper()
        self.text(panel,20.03,'%s    /    RGB  %04d'%(phase,d['frames']),.94,GREEN if d['fresh'] else AMBER)
        self.preview(panel,13.15,.083)
        pan,tilt = np.degrees(d['head'])
        self.text(panel,6.45,'PAN  %+04.0f     /     TILT  %+04.0f deg'%(pan,-tilt),.86,'b6cde6')
        rows = list(zip(('A / Ground','A / Lower','A / Upper'),d['pct']))
        rows += [('B / Meters',50*sum(map(bool,d['meters']))),('C / O2 rings',d['oxygen'])]
        for zone in ('C','D'):
            flags = [flag for name,flag in d['stations'].items() if name.startswith(zone)]
            rows.append((f'{zone} / Stops ({sum(flags)}/{len(flags)})',100*sum(flags)/len(flags)))
        rows += [('D / Pipe',d['pipe']),('Roads',d['road'])]
        for i,(label,n) in enumerate(rows):
            y = 4.35-i*2.58
            self.text(panel-4.42,y,label,.91)
            self.text(panel+6.98,y,'%.1f%%'%n,.94,GREEN)
            self.box(panel,y-.89,19,.25,'385269')
            if n:
                self.box(panel-9.5+n*.095,y-.89,n*.19,.25,GREEN,-.25)
        self.text(panel,-19.4,'%.1f m     /     %.1f s'%(d['distance'],d['seconds']),1.03)
        self.text(panel,-21.7,'DOCK   /   %.3f m'%d['dock_error'],.95,'ffe28f')
        self.publish_markers()


if __name__ == '__main__':
    rclpy.init()
    try:
        rclpy.spin(PlantView())
    except KeyboardInterrupt:
        pass
