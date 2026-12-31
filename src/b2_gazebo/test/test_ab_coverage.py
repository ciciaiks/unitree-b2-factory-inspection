"""Standalone tests for the coverage geometry, actuator schedule and meter decoding."""
from math import atan2,pi
from pathlib import Path
import sys
import unittest
import xml.etree.ElementTree as ET
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'scripts'))
from ab_geometry import TANKS, route, drive, aim, wrap
from ab_observation import Survey, camera, decode, project


class ABTest(unittest.TestCase):
    def test_world_and_route(self):
        world = ET.parse(ROOT/'worlds/coverage_ab.world')
        for i,c in enumerate(TANKS,1):
            pos = world.find(f".//model[@name='acid_tank_{i}']/pose")
            np.testing.assert_allclose(np.fromstring(pos.text,sep=' ')[:2],c)
        self.assertEqual(len(world.findall(".//model[@name='meter_w']/link/visual")),17)
        data = (ROOT/'maps/coverage_ab.pgm').read_bytes().split(b'255\n',1)[1]
        free = np.flipud(np.frombuffer(data,np.uint8).reshape(940,1260)==254)
        dy,dx = np.mgrid[-15:16,-15:16]
        circle = dx**2+dy**2 <= 15**2
        for task in ('A','B','AB'):
            path = route(task)
            self.assertEqual(path[-1][:2],(0,0))
            self.assertEqual([g[4] for g in path if g[4]],[1,2] if 'B' in task else [])
            xy = np.vstack(([0.,0.],np.array([g[:2] for g in path])))
            for a,b in zip(xy,xy[1:]):
                pts = np.linspace(a,b,2+int(np.linalg.norm(a-b)/.04))
                x,y = ((pts+[31.5,23.5])/.05).astype(int).T
                self.assertTrue(free[y[:,None]+dy[circle],x[:,None]+dx[circle]].all(),(a,b))

    def test_orbit_and_angles(self):
        for goal in route('A'):
            x,y,tank,sign,_,_ = goal
            if not tank:
                continue
            cx,cy = TANKS[tank-1]
            pose = (x,y,atan2(y-cy,x-cx)+sign*pi/2,1)
            self.assertAlmostEqual(aim(pose,goal,0)[0],sign*pi/4)
            self.assertAlmostEqual(aim(pose,goal,1)[0],sign*pi/2)
        self.assertAlmostEqual(wrap(2*pi+.2),.2)
        self.assertEqual(drive((0,0,pi),route('B')[0],.4)[0],0.)

    def test_camera_and_visible_side(self):
        survey = Survey()
        pose = (-20.05,10.,pi/2,.505)
        image = np.full((540,960,3),90,np.uint8)
        survey.observe(pose,(pi/2,0.),image,480)
        self.assertTrue(survey.seen.any())
        self.assertFalse(survey.seen[survey.points[:,0]<-23.5].any())
        count = survey.seen.sum()
        survey.observe(pose,(pi/2,0.),image,480)
        self.assertEqual(survey.seen.sum(),count)
        origin,axes = camera((16.5,9.85,pi,.505),(0,-.51))
        self.assertIsNone(decode(image,origin,axes,480,0))

    def test_display_projection(self):
        world = ET.parse(ROOT/'worlds/coverage_ab.world')
        for index,(x,name,reading) in enumerate([(16.5,'meter_w','236'),(25.3,'meter_e','418')]):
            origin,axes = camera((x,9.85,pi,.505),(0,-.51))
            model = world.find(f".//model[@name='{name}']")
            local = np.fromstring(model.findtext('pose'),sep=' ')[:3]
            img = np.zeros((540,960,3),np.uint8)
            for bar in model.findall('link/visual'):
                if bar.find('material/emissive') is None:
                    continue
                center = local + np.fromstring(bar.findtext('pose'),sep=' ')[:3]
                uv,_ = project(np.array([center]),origin,axes,480)
                u,v = np.rint(uv[0]+[480,270]).astype(int)
                img[v-2:v+3,u-2:u+3,1] = 255
            self.assertEqual(decode(img,origin,axes,480,index),reading)
            survey = Survey()
            for i in range(3):
                survey.observe((x,9.85,pi,.505),(0,-.51),img,480)
                self.assertEqual(survey.readings[index],reading if i==2 else '')


if __name__=='__main__':
    unittest.main()
