"""Offline synthetic tests for association, observability and false completion."""
import json
import math
import unittest

if __package__:
    from .spatial63 import Spatial, LIMIT, HISTORY
else:
    from spatial63 import Spatial, LIMIT, HISTORY


BOX = [380, 150, 620, 850]


def pose(y=0., x=0., target=(3., 0.), laser=True):
    return dict(x=x, y=y, yaw=math.atan2(target[1]-y, target[0]-x),
                cx=.5, fx=.8, hit=target if laser else None)


class TestSpatial(unittest.TestCase):
    def setUp(self):
        self.s = Spatial()

    def add(self, i, p, kind='door', issue='clear', edge='none', conf=.9, box=BOX):
        return self.s.observe(i, float(i), kind, issue, edge, conf, p, box)

    def anchor(self, p, kind='door'):
        return self.add(1, p, kind, 'cut', 'top', box=[380,0,620,850])

    def test_laser_pair_and_later_obstruction(self):
        first = self.anchor(pose())
        self.assertEqual(first['source'], 'laser_hint')
        self.assertEqual(first['status'], 'open')
        q = self.add(2, pose(.65))
        self.assertEqual((q['status'], q['ranges'], q['seqs']), ('closed', 2, [1,2]))
        self.assertAlmostEqual(q['xy'][0], 3.)
        self.assertAlmostEqual(q['xy'][1], 0.)
        self.add(3, pose(.9), issue='blocked')
        self.assertEqual(self.s.items()[0]['status'], 'closed')
        self.assertEqual(first['seqs'], [1])

    def test_window_requires_three_independent_rays(self):
        self.anchor(pose(), 'window')
        q = self.add(2, pose(-.6), 'window')
        self.assertEqual((q['status'], q['ranges']), ('open', 0))
        self.assertNotEqual(self.add(3,pose(-.6), 'window')['status'],'closed')
        q = self.add(4, pose(.7), 'window')
        self.assertEqual((q['status'],q['rays']),('closed',4))

    def test_parallel_close_wrong_range_and_wrong_width(self):
        wrong = pose(.65)
        wrong['hit'] = (6., -.65)
        for p, box in [(pose(),BOX), (pose(.12),BOX), (wrong,BOX),
                       (pose(.65),[250,150,750,850]), (pose(.65),[380,0,620,850])]:
            self.setUp()
            self.anchor(pose())
            self.assertNotEqual(self.add(2,p,box=box)['status'],'closed')
            self.assertEqual(self.s.items()[0]['status'],'open')

    def test_ambiguous_no_best_guess(self):
        self.anchor(pose())
        self.add(2, pose(.01),issue='cut',edge='bottom')
        q = self.add(3, pose(.65))
        self.assertEqual(q['status'],'review')
        self.assertTrue(all(i['status']!='closed' for i in self.s.items()))

    def test_off_axis_and_angular_wrap(self):
        p=pose()
        p['yaw']=.10
        self.assertEqual(self.add(1,p,box=[540,100,620,900])['source'],'laser_hint')
        self.assertAlmostEqual(self.s.items()[0]['yaw'],.1-math.atan(.1))
        self.setUp()
        self.anchor(pose(-.3,target=(-3.,0.)))
        self.assertEqual(self.add(2,pose(.3,target=(-3.,0.)))['status'],'closed')

    def test_low_confidence_and_noisy_geometry(self):
        self.anchor(pose(), 'wall')
        self.assertEqual(self.add(2,pose(.5),'wall',conf=.72)['status'],'open')
        self.assertIsNone(self.add(3,pose(.7),'wall',conf=True))
        self.assertIsNone(self.add(3,pose(.7),'wall',conf=math.nan))
        self.assertIsNone(self.add(3,pose(.7),'wall',conf=.21))
        self.assertIsNone(self.add(2,pose(.7),'wall'))
        self.assertIsNone(self.add(0,pose(.7),'wall'))
        self.assertIsNone(self.add(3,pose(.7),issue='unknown'))
        self.assertIsNone(self.add(3,pose(.7),kind='other'))
        q=self.add(3,dict(yaw=math.nan))
        self.assertIsNone(q['yaw'])
        json.dumps(self.s.items(),allow_nan=False)

    def test_visual_only_restrictions(self):
        for kind,issue,edge in [('glass','cut','top'),('door','cut','left'),
                                ('door','blur','none'),('corner','glare','top'),
                                ('door','blocked','top')]:
            self.setUp()
            q=self.add(1,pose(),kind,issue,edge)
            self.assertEqual((q['status'],q['xy']),('review',None))
            for i in range(2,5):
                self.assertNotEqual(self.add(i,pose(i*.7),kind)['status'],'closed')
        self.assertEqual(self.add(5,None)['status'],'review')

    def test_bounds(self):
        for i in range(100):
            self.add(i,None,issue='blocked')
        self.assertEqual(len(self.s.items()),LIMIT)
        self.setUp()
        self.anchor(pose())
        for i in range(2,50):
            self.add(i,pose(.7),issue='partial',edge='top')
        self.assertEqual(len(self.s.items()),1)
        self.assertEqual(self.s.items()[0]['rays'],HISTORY)
        self.assertEqual(len(self.s.items()[0]['seqs']),HISTORY)


if __name__=='__main__':
    unittest.main()
