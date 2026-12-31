from itertools import permutations
import unittest

from dynamic import load, HOME
from scored import ScoredDispatch,read_policy


class EventTests(unittest.TestCase):
    def setUp(self):
        self.c,self.z,self.r = load(plant=True)
        self.c.update(population=20,generations=20)
        self.p = read_policy()
        self.p['events'] = []
        self.s = ScoredDispatch(self.c,self.z,self.r,self.p)

    def request(self,i,score=None,kind='report',**extra):
        e=dict(at=self.s.now,kind=kind,zone=i,**extra)
        if score is not None:
            e['score']=score
        self.s.change(e)

    def test_initial_minimum_respecting_deadlines(self):
        route,_=self.s.plan()
        best = min(self.s.decode(x) for x in permutations(self.z))
        self.assertEqual(self.s.decode(route[:-1])[0],best[0])
        self.assertEqual(route, list('DCBA')+[HOME])
        self.assertTrue(all(self.s.priority(i)==0 for i in self.z))

    def test_higher_emergency_beats_earlier_event(self):
        self.request('A',80)
        self.request('B',99)
        self.assertEqual(self.s.plan()[0][:2],['B','A'])
        self.s.closed.add('B')
        self.assertEqual(self.s.plan()[0][0],'A')
        self.s.closed.clear()
        self.s.blocked.add((HOME,'B'))
        self.assertNotEqual(self.s.plan()[0][0],'B')

    def test_forced_return_overrides_emergency(self):
        self.request('B',100)
        self.s.pos,self.s.bat = 'D',21
        self.assertEqual(self.s.plan()[0][0],HOME)
        self.s.bat=1
        self.assertEqual(self.s.plan()[0],[])

    def test_shared_visit(self):
        self.request('C',10)
        self.request('C',15)
        route,_ = self.s.plan()
        self.assertEqual(route.count('C'),1)
        self.assertTrue(all(j['mode']=='同区合并' for j in self.s.jobs))

    def test_only_detour_when_feasible(self):
        s=self.s
        s.pending.clear()
        s.pos='C'
        self.request('B',30)
        self.assertEqual(s.plan()[0],['B',HOME])
        self.assertAlmostEqual(s.insertions['B'],5.2)
        self.p['max_detour_m']=5
        self.assertEqual(s.plan()[0],[HOME])
        self.p['max_detour_m']=12
        self.p['max_extra_s']=50
        self.assertEqual(s.plan()[0],[HOME])
        self.p['max_extra_s']=300
        s.bat=25
        self.assertEqual(s.plan()[0],[HOME])

    def test_cannot_delay_periodic(self):
        s=self.s
        s.pending={'A'}
        s.pos='C'
        s.due['A']=330
        self.request('B',30)
        self.assertEqual(s.plan()[0],['A',HOME])
        s.due['A']=800
        self.assertIn('B',s.plan()[0])

    def test_low_waits_and_promotes(self):
        s=self.s
        s.pending.clear()
        self.request('B',20)
        self.assertEqual(s.plan()[0],[])
        s.now=self.p['max_wait_s']
        self.assertEqual(s.plan()[0],['B',HOME])
        self.assertEqual(s.jobs[0]['mode'],'等待升级')

    def test_deadline_promotes(self):
        self.s.pending.clear()
        self.request('B',20,within_s=160)
        self.assertEqual(self.s.plan()[0][0],'B')
        self.assertIn('B',self.s.urgent)

    def test_unknown_and_explicit_score(self):
        self.s.pending.clear()
        self.request('A')
        self.assertFalse(self.s.plan()[0])
        self.assertEqual(self.s.jobs[0]['status'],'待人工分级')
        self.request('D',90)
        self.assertEqual(self.s.plan()[0][0],'D')

    def test_safety_stop(self):
        self.p['events']=[dict(at=0,kind='safety')]
        s=ScoredDispatch(self.c,self.z,self.r,self.p).run()
        self.assertIn('暂停',s.reason)
        self.assertFalse(s.records)

    def test_invalid_grade(self):
        self.p['events']=[dict(at=0,kind='photo',zone='A',score=110)]
        with self.assertRaises(ValueError):
            ScoredDispatch(self.c,self.z,self.r,self.p)

    def test_demo(self):
        c,z,r=load(plant=True)
        s=ScoredDispatch(c,z,r,read_policy()).run()
        self.assertEqual(s.pos,HOME)
        self.assertTrue(any(j['mode']=='顺路插入' for j in s.jobs))
        self.assertTrue(any(j['mode']=='同区合并' for j in s.jobs))
        self.assertTrue(all(r['bat']>=r.get('required',0) for r in s.records))
