import csv
import unittest

import numpy as np
import yaml
from scipy import ndimage

import pilot


class CoverageTests(unittest.TestCase):
    def test_occlusion_and_range(self):
        yard = pilot.Yard.__new__(pilot.Yard)
        yard.origin = np.zeros(2)
        yard.res = .05
        yard.free = np.ones((150, 150), dtype=bool)
        yard.free[:, 50] = False
        targets = np.array([[2., 1.], [3., 1.], [1., 6.5]])
        values = pilot.sight_ranges(yard, np.array([[1., 1.]]), targets)
        np.testing.assert_equal(values, [[1., np.inf, np.inf]])

    def test_marginal_coverage(self):
        stops = np.array([[0, 0], [1, 0], [2, 0], [3, 0]])
        seen = np.array([[1, 1, 0, 0], [1, 1, 1, 0],
                         [0, 0, 1, 1], [1, 1, 0, 0]], bool)
        self.assertEqual(pilot.select(stops, seen, 'greedy', 2), [0, 2])
        self.assertEqual(pilot.select(stops, seen, 'spread', 2), [0, 3])

    def test_exports_on_full_resolution_map(self):
        yard = pilot.Yard()
        labels = ndimage.label(yard.clearance >= .80)[0]
        original = yaml.safe_load(pilot.POINTS.read_text(encoding='utf-8'))['waypoints']
        with (pilot.OUT/'metrics.tsv').open(encoding='utf-8') as f:
            rows = list(csv.DictReader(f, delimiter='\t'))
        self.assertEqual(len(rows), len(pilot.METHODS)*len(pilot.RADII))
        for row in rows:
            if row['method'] == 'budget':
                self.assertLessEqual(float(row['grid_m_incl_base']), pilot.CONFIG['max_distance_m'])
        for filename, method in [('pilot_sim.yaml', 'greedy'), ('budget_sim.yaml', 'budget')]:
            plan = yaml.safe_load((pilot.OUT/filename).read_text(encoding='utf-8'))
            self.assertEqual(plan['frame_id'], 'map')
            wp = plan['waypoints']
            self.assertEqual(''.join(p['name'][0] for p in wp), 'AAAABBBBCCCCD')
            self.assertTrue(all(p in wp for p in original))
            xy = [(p['x'], p['y']) for p in wp]
            self.assertEqual(len(set(xy)), len(wp))
            nodes = yard.nodes([pilot.CONFIG['start'], *xy, pilot.CONFIG['charger']])
            x, y = yard.pixels([pilot.CONFIG['start'], *xy, pilot.CONFIG['charger']]).T
            self.assertGreater(labels[y[0], x[0]], 0)
            self.assertTrue(np.all(labels[y, x] == labels[y[0], x[0]]))
            distance = sum(yard.distances(u)[v] for u, v in zip(nodes, nodes[1:]))
            row = next(r for r in rows if r['radius_m'] == '4' and r['method'] == method)
            self.assertAlmostEqual(distance, float(row['grid_m_incl_base']), delta=.051)


if __name__ == '__main__':
    unittest.main()
