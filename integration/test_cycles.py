"""Test parity with the offline clock, then check the recorded ROS evidence."""
import unittest
import json
from pathlib import Path
import numpy as np
from cycle_model import boundary, complete, experiment, next_wake, HOME
from check_connectors import verify
from study import STUDY, CASES, process, gaps
from PIL import Image


def replay(case):
    """Feed estimated segment costs in lieu of ROS feedback for parity testing."""
    s = experiment(case).ga
    visits = []
    for _ in range(150):
        events = []
        while s.events and s.events[0]['at'] <= s.now:
            events.append(s.events.pop(0))
        order,_ = boundary(s,events,lambda **kw:None)
        if not order and s.now>=s.c['duration_s']:
            return s,visits
        if not order:
            s.now = min([next_wake(s)]+[e['at'] for e in s.events])
            continue
        key = order[0]
        s.previous = [k for k in order[1:] if k!=HOME]
        if key == s.pos == HOME:
            s.now += s.c['charge_s']
            s.bat = 100
            continue
        travel = s.distance(s.pos,key)
        seconds = travel/s.speed
        if key!=HOME:
            seconds += s.zones[key].seconds
            travel += s.zones[key].meters
        complete(s,key,travel,s.now+seconds)
        visits.append(key)
    raise AssertionError('No termination')


class RepeatedMissionTests(unittest.TestCase):
    def test_reference_parity(self):
        for case in CASES:
            with self.subTest(case=case):
                ref = experiment(case).ga.run()
                s, seq = replay(case)
                expected = [r['target'] for r in ref.records if r['meters']>0]
                self.assertEqual(seq,expected)
                self.assertAlmostEqual(s.now,ref.now)
                self.assertAlmostEqual(s.bat,ref.bat)
                self.assertEqual(s.pending,ref.pending)
                self.assertEqual(s.pos,HOME)
                self.assertEqual([(j['status'],j['mode']) for j in getattr(s,'jobs',[])],
                                 [(j['status'],j['mode']) for j in getattr(ref,'jobs',[])])

    def test_all_modified_links(self):
        self.assertEqual(len(verify()),4)

    def test_low_battery_goes_home_first(self):
        s = experiment('scored').ga
        s.pos = 'A'
        order,_ = boundary(s,[dict(kind='battery',pct=23,at=0)],lambda **kw:None)
        self.assertEqual(order[0],HOME)
        with self.assertRaisesRegex(ValueError,'reserve'):
            boundary(s,[dict(kind='battery',pct=10,at=0)],lambda **kw:None)

    def test_gap_accounts_for_heading(self):
        data = np.zeros((2,12))
        data[:,4] = 1
        data[1,3] = np.pi/2
        cart,_ = gaps(data)
        np.testing.assert_allclose(cart,[.12,.40])

    def test_documented_runs(self):
        for case in CASES:
            folder = STUDY/case
            if not (folder/'summary.json').exists():
                self.skipTest('No archived Gazebo study')
            archived = json.loads((folder/'summary.json').read_text(encoding='utf8'))
            new = process(folder,write=False)
            self.assertEqual(archived,new)
            self.assertGreater(new['checks']['min_margin_pp'],0)
            self.assertTrue(all(e['crossed'] for e in new['encounters']))
            self.assertTrue(all(r['frames']>0 for r in new['observations']))
            self.assertEqual(len(new['observations']),len(set(
                v['archive'] for v in new['observations'])))
            for v in new['observations']:
                folder_v = folder/v['archive']
                records = (folder_v/'images.jsonl').read_text(encoding='utf8').splitlines()
                self.assertGreater(len(records),0)
                self.assertEqual(len(records),v['photos'])
                for raw in records:
                    with Image.open(folder_v/(json.loads(raw)['subject']+'.png')) as frame:
                        frame.verify()
                if v['area']=='B':
                    self.assertEqual([str(v['M01']),str(v['M02'])],['236','418'])
                if v['area'] in ('C','D'):
                    self.assertEqual(v['stations'],v['expected'])

    def test_revised_connector_run(self):
        path = STUDY/'connector'
        if not (path/'link.json').is_file():
            self.skipTest('No archived connector run')
        ack = json.loads((path/'link.json').read_text(encoding='utf8'))
        self.assertTrue(ack['success'])
        self.assertLess(np.linalg.norm(np.array(ack['pose'][:2])-[-5.4,-4.1]),.10)
        from check_connectors import obstacles
        from mission import MAP, ROOT
        points = np.loadtxt(path/'motion.tsv',skiprows=1)[:,1:3]
        for source in [MAP/'coverage_plant_lio.yaml', ROOT/'src/b2_gazebo/maps/coverage_plant.yaml']:
            self.assertGreater(obstacles(source).query(points)[0].min(),.8)


if __name__=='__main__':
    unittest.main()
