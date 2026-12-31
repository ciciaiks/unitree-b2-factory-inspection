import unittest
import numpy as np
from zone_optics import Yard, MAP, OUT, B, V2, WIDE, plans, visible, trial, targets, sample


class ZoneTests(unittest.TestCase):
    def test_range_and_occlusion(self):
        p = np.array([0.,0.])
        ground = np.array([[1.,0,0],[2.2,0,0],[-1.,0,0]])
        self.assertEqual(visible(p,0,ground,V2,[-45]).tolist(),[True,False,False])
        # The back of a tank must fail even if it is inside the image.
        wall = np.array([[2.34,0,1],[-2.34,0,1]])
        self.assertEqual(visible(np.array([3.45,0]),np.pi,wall,np.array([[0.,0.]]),[0]).tolist(),
                         [True,False])

    def test_routes(self):
        for path,mp in zip([*plans(),B],[MAP,OUT/'coverage_wide.yaml',MAP]):
            yard = Yard(mp)
            pts,_ = sample(path,.01)
            x,y = yard.pixels(pts).T
            self.assertGreaterEqual(yard.clearance[y,x].min(),.80)
            self.assertTrue(yard.reachable[yard.nodes(pts)].all())
            np.testing.assert_allclose(path[0],path[-1])

    def test_floor_yaw(self):
        bands = targets(WIDE,21.4)[:1]
        path = plans()[1]
        direct,_ = trial(WIDE,path,bands,.8,[-45],0)
        lead,_ = trial(WIDE,path,bands,.8,[-45],45)
        self.assertLess(direct[0].mean(),.8)
        self.assertTrue(lead[0].all())
