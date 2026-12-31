import unittest
from dataclasses import replace

from dynamic import Dispatch, HOME, load


class DynamicTests(unittest.TestCase):
    def setUp(self):
        self.c,self.z,self.roads = load()
        self.c.update(events=[],population=12,generations=6)

    def test_demo(self):
        d = Dispatch(*load()).run()
        frames = {f['kind']:f for f in d.frames}
        self.assertNotIn('A',frames['close']['after'])
        self.assertIn('A',frames['open']['after'])
        f = frames['block']
        self.assertEqual((f['pos'], f['before'][0]),('B','C'))
        self.assertNotEqual(f['after'][0],'C')
        self.assertEqual(frames['battery']['after'][0],HOME)
        self.assertTrue(any(r['action']=='充电' for r in d.records))
        self.assertFalse(d.reason)
        self.assertEqual(d.pos,HOME)
        for r in d.records:
            if r['target'] != HOME:
                self.assertAlmostEqual(r['service_s'],self.z[r['target']].seconds)
                self.assertGreaterEqual(r['bat'],r['required'])
        self.assertEqual([r['target'] for r in d.records if r['action']=='紧急'],['E','B'])

    def test_closed_then_open(self):
        self.c.update(duration_s=400,events=[dict(at=0,kind='close',zone='D'),
                       dict(at=190,kind='open',zone='D')])
        d = Dispatch(self.c,{'D':self.z['D']},self.roads).run()
        self.assertEqual(d.records[0]['action'],'待命')
        self.assertEqual(d.records[1]['start'],190)

    def test_recurrent_and_urgent(self):
        z = replace(self.z['D'],period=500,lead=155)
        self.c.update(duration_s=800,events=[dict(at=170,kind='urgent',zone='D',within_s=200)])
        d = Dispatch(self.c,{'D':z},self.roads).run()
        visits = [r for r in d.records if r['target']=='D']
        self.assertEqual(len(visits),3)
        self.assertEqual(visits[1]['action'],'紧急')
        self.assertAlmostEqual(visits[2]['due'],visits[1]['finish']+500)
        self.assertAlmostEqual(visits[2]['start'],visits[2]['due']-155)

    def test_priority(self):
        d = Dispatch(self.c,self.z,self.roads)
        low = d.priority('B')
        d.now += 200
        self.assertGreater(d.priority('B'),low)
        d.change(dict(kind='urgent',zone='B',at=200,within_s=300))
        self.assertEqual(d.plan()[0][0],'B')

    def test_unreachable_no_dispatch(self):
        self.roads['D',HOME] = float('inf')
        d = Dispatch(self.c,{'D':self.z['D']},self.roads).run()
        self.assertEqual(d.pending,{'D'})
        self.assertTrue(all(r['action']=='待命' for r in d.records))

    def test_unsafe_return_stops(self):
        self.c.update(events=[dict(at=10,kind='battery',pct=1)])
        d = Dispatch(self.c,{'D':self.z['D']},self.roads).run()
        self.assertIn('暂停',d.reason)
        self.assertEqual(d.pos,'D')
        self.assertEqual(len(d.records),1)

    def test_no_future_information(self):
        x = Dispatch(self.c,self.z,self.roads).plan()
        self.c.update(events=[dict(at=100,kind='urgent',zone='H',within_s=300)])
        self.assertEqual(x,Dispatch(self.c,self.z,self.roads).plan())

    def test_directed_block(self):
        d = Dispatch(self.c,self.z,self.roads)
        d.change({'kind':'block','from':'B','to':'C'})
        self.assertFalse(d.fit('B',100,'C'))
        self.assertTrue(d.fit('C',100,'B'))
        d.change({'kind':'unblock','from':'B','to':'C'})
        self.assertTrue(d.fit('B',100,'C'))

    def test_plant_events(self):
        d = Dispatch(*load(plant=True)).run()
        f = {x['kind']:x for x in d.frames}
        self.assertEqual(set(d.zones),set('ABCD'))
        for kind,old,new in [('urgent','B','C'),('block','B','A'),('battery','C',HOME)]:
            self.assertEqual(f[kind]['before'][0],old)
            self.assertEqual(f[kind]['after'][0],new)
        self.assertIn('B',f['open']['after'])
        self.assertEqual(d.pos,HOME)
