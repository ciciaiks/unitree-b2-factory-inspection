import unittest
import numpy as np
from mission import Mission, HOME, wp, length, corners
from bypass import Bypass
from crossing import Crossing


class MissionTests(unittest.TestCase):
    def test_round(self):
        m = Mission()
        s = m.ga
        self.assertEqual(s.plan()[0], ['D','C','B','A',HOME])
        for e in s.events:
            s.now = e['at']
            s.change(e)
        m.finish('D', 41.5, 100)
        self.assertEqual(s.plan()[0], ['B','C','A',HOME])
        self.assertEqual(s.jobs[2]['mode'], '同区合并')
        self.assertEqual(s.jobs[3]['status'], '待人工分级')
        for i, t in [('B',270),('C',550),('A',1020)]:
            self.assertEqual(s.plan()[0][0], i)
            route = m.route(i)
            self.assertEqual(tuple(route[-1][:2]), s.zones[i].exit)
            m.finish(i, length([s.zones[s.pos].exit]+route), t)
        self.assertFalse(s.pending)
        self.assertEqual(m.route(HOME)[-1][5], 'dock')
        self.assertEqual(len(m.route(HOME)), 9)
        s.bat = 26
        self.assertNotIn('road', [p[-1] for p in m.route(HOME)])

    def test_cost_preserving_compression(self):
        for path in Mission().paths.values():
            self.assertAlmostEqual(length(corners(path)), length(path), places=5)

    def test_wait_for_departure(self):
        gate = Crossing(11.5)
        def frame(t, y):
            points = np.column_stack([np.full(17, 1.93), y+np.linspace(-.26,.26,17)])
            return gate.update(t, (9.4,0,0), wp([18,0]), points)
        for i in range(20):
            self.assertIsNone(frame(i*.1, 1.7))
            self.assertTrue(gate.wait)
        for i in range(20,40):
            self.assertIsNone(frame(i*.1, 1.7-(i-20)*.065))
        self.assertTrue(gate.wait)
        for i in range(40,76):
            frame(i*.1, 1.7-(i-20)*.065)
        self.assertTrue(gate.released)
        self.assertFalse(gate.wait)

    def test_bypass_needs_stable_returns_and_clear_corridor(self):
        for allowed in (True, False):
            b = Bypass(lambda path: allowed)
            cloud = np.column_stack([np.full(23, 3.8), np.linspace(-.35,.35,23)])
            result = [b.update(i*.1, (-15,0,0), wp([0,0]), cloud) for i in range(12)]
            self.assertFalse(any(result[:-1]))
            self.assertEqual(bool(result[-1]), allowed)


if __name__ == '__main__':
    unittest.main()
