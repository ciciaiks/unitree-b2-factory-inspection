"""Regression checks for the full fixed patrol, using only numpy and the package."""
import math
import tempfile
import json
from pathlib import Path
import sys
import unittest
import xml.etree.ElementTree as ET
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'scripts'))
from plant_geometry import DOCK, STOPS, OXYGEN, parked, plant_route, plant_aim
from plant_survey import PlantSurvey
from plant_archive import PlantArchive

RGB = np.zeros((540,960,3),np.uint8)


class PlantTest(unittest.TestCase):
    def test_layout(self):
        world = ET.parse(ROOT/'worlds/coverage_plant.world')
        for name,xy in [('b2_charge_station',DOCK[:2]),('oxygen_vessel_1',OXYGEN[0]),
                        ('oxygen_vessel_2',OXYGEN[1])]:
            pos = world.find(f".//model[@name='{name}']/pose")
            np.testing.assert_allclose(np.fromstring(pos.text,sep=' ')[:2],xy)
        shapes = world.findall(".//model[@name='substation_fence']/link/collision/pose")
        locations = [tuple(np.fromstring(s.text,sep=' ')[:2]) for s in shapes]
        self.assertIn((26.7,-19.),locations)
        for key,(station,points) in STOPS.items():
            if key[2]=='V':
                self.assertIn((station[0],-20.35 if key[0]=='C' else -19.6),locations)
            if key.startswith('D-P'):
                pump = world.find(f".//model[@name='water_pump_{4-int(key[-1])}']")
                origin = np.fromstring(pump.findtext('pose'),sep=' ')[:3]
                disc = pump.find("link/visual[@name='visual14']")
                center = np.fromstring(disc.findtext('pose'),sep=' ')[:3]
                half = float(disc.findtext('geometry/cylinder/length'))/2
                self.assertGreaterEqual(center[1]-half,.149-1e-6)
                np.testing.assert_allclose(origin+center+[0,half,0],points[1])

    def test_circuit(self):
        path = plant_route()
        self.assertEqual(path[-1][:2],DOCK[:2])
        self.assertEqual([g[4] for g in path if g[4]],[1,2])
        self.assertCountEqual([g[5] for g in path if g[5] in STOPS],STOPS.keys())
        self.assertEqual({g[2] for g in path},{-2,-1,0,1,2,3,4})
        self.assertTrue(parked(DOCK))
        self.assertFalse(parked((DOCK[0]+.11,*DOCK[1:])))
        self.assertFalse(parked((*DOCK[:2],-math.pi/2)))
        data = (ROOT/'maps/coverage_plant.pgm').read_bytes().split(b'255\n',1)[1]
        free = np.flipud(np.frombuffer(data,np.uint8).reshape(940,1260)==254)
        dy,dx = np.mgrid[-16:17,-16:17]
        circle = dx**2+dy**2 <= 16**2
        xy = np.array([DOCK[:2]]+[g[:2] for g in path])
        for a,b in zip(xy,xy[1:]):
            pts = np.linspace(a,b,2+int(np.linalg.norm(a-b)/.01))
            x,y = ((pts+[31.5,23.5])/.05).astype(int).T
            self.assertTrue(free[y[:,None]+dy[circle],x[:,None]+dx[circle]].all(),(a,b))

    def test_stations(self):
        s = PlantSurvey()
        for goal in plant_route():
            if goal[5] not in STOPS:
                continue
            s.phase = goal[5]
            pose = (*goal[:2],0.,.505)
            head = plant_aim(pose,goal,0.)
            s.observe(pose,head,RGB,480.)
            s.observe(pose,(head[0]+math.pi,0.),RGB,480.)
            self.assertEqual(s.hits[s.phase],0)
            for i in range(3):
                s.observe(pose,head,RGB,480.)
                self.assertEqual(s.results()['stations'][s.phase],i==2)
        self.assertTrue(all(s.results()['stations'].values()))
        self.assertFalse(any(s.readings))

    def test_ring_and_line_masks(self):
        s = PlantSurvey()
        for g in plant_route():
            if g[2]>=0:
                continue
            s.tank = g[2]
            pose = (*g[:2],.5,.505)
            for t in (0.,1.1):
                s.observe(pose,plant_aim(pose,g,t),RGB,480.)
        self.assertEqual(s.results()['oxygen_by_tank'],[100.,100.])
        self.assertFalse(s.logged['road'].any())
        self.assertFalse(s.logged['pipe'].any())
        for key,bits in s.results()['lines'].items():
            raw = np.unpackbits(np.frombuffer(bytes.fromhex(bits),np.uint8))
            np.testing.assert_array_equal(raw[:len(s.logged[key])],s.logged[key])

    def test_archive(self):
        with tempfile.TemporaryDirectory() as tmp:
            s = PlantSurvey()
            archive = PlantArchive(tmp)
            s.phase = 'D-P1'
            for i in range(5):
                s.hits[s.phase] = min(i,3)
                archive.frame(s,RGB,(0.,0.),i)
            self.assertTrue((archive.path/'D-P1.png').exists())
            self.assertEqual(json.loads((archive.path/'images.jsonl').read_text())['stamp'],3)
            for phase in ('D-P1','DONE','DONE'):
                archive.status(dict(phase=phase))
            lines = (archive.path/'patrol.jsonl').read_text().splitlines()
            self.assertEqual([json.loads(line)['phase'] for line in lines],['D-P1','DONE'])


if __name__=='__main__':
    unittest.main()
