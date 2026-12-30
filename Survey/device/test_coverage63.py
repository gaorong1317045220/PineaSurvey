import json
import math
import unittest

if __package__:
    from .coverage63 import Coverage
else:
    from coverage63 import Coverage


class CoverageTests(unittest.TestCase):
    def setUp(self):
        self.c = Coverage()
        self.t = 0.

    def sweep(self, start, stop, depth=3., side=0.):
        for i in range(11):
            y = start + (stop - start) * i / 10
            self.t += 0.1
            self.c.add(self.t, side, 0., math.atan2(y, depth-side), depth, y)

    def test_wrap_and_empty(self):
        self.assertIsNone(self.c.snapshot(0.)['unseen_yaw'])
        self.c.add(1., 0., 0., -math.pi+0.01)
        self.c.add(2., 0., 0., math.pi-0.01)
        self.assertEqual(self.c.snapshot(2.)['sectors'], 1)
        self.assertAlmostEqual(self.c.snapshot(2.)['unseen_yaw'], 0.)
        for i in range(12):
            if i != 5:
                self.c.add(3.+i, 0., 0., i*math.pi/6)
        self.assertAlmostEqual(self.c.snapshot(14.)['unseen_yaw'], 5*math.pi/6)
        self.c.add(15., 0., 0., 5*math.pi/6)
        self.assertIsNone(self.c.snapshot(15.)['unseen_yaw'])

    def test_hole_and_revisit(self):
        from closure63 import Checklist
        check=Checklist()
        self.sweep(-1.8, -0.6)
        self.sweep(1.8, 0.6)
        a = self.c.snapshot(self.t)
        self.assertEqual(a['segments'], 2)
        self.assertAlmostEqual(a['gap_m'], 1.2)
        check.update(self.t,'VIO',a)
        self.assertEqual(len(check.holes),1)
        check.update(self.t+3,'VIO',self.c.snapshot(self.t+3))
        self.assertEqual(len(check.holes),1)
        self.assertAlmostEqual(a['target_yaw'], 0.)
        self.assertIsNone(self.c.snapshot(self.t+3)['target_yaw'])
        self.sweep(0.5, -0.5)
        check.update(self.t,'VIO',self.c.snapshot(self.t))
        self.assertEqual((len(check.holes),check.filled),(0,1))
        self.assertIsNone(self.c.snapshot(self.t)['gap_m'])

    def test_depth_jump_and_outliers(self):
        self.sweep(-1.8, -0.6)
        self.sweep(0.6, 1.8, depth=3.6)
        self.t += .1
        self.c.add(self.t, 0., 0., 0., 3., 1.5)
        self.assertIsNone(self.c.snapshot(self.t)['gap_m'])
        self.c.add(self.t+1, 0., 0., 0., math.nan, 0.)
        self.c.add(self.t+2, 0., 0., 0., 26., 0.)
        self.c.add(self.t+3, math.inf, 0., 0., 1., 0.)
        self.c.add(self.t, 0., 0., 0., 1., 0.)
        a = self.c.snapshot(self.t+2)
        self.assertEqual(a['hits'], 23)
        json.dumps(a, allow_nan=False)

    def test_corner(self):
        self.sweep(-2., -0.7)
        for i in range(10):
            self.t += .1
            self.c.add(self.t, 0., 0., .4, 3.+i*.15, 1.)
        self.assertEqual(self.c.snapshot(self.t)['segments'], 2)
        self.assertIsNone(self.c.snapshot(self.t)['gap_m'])

    def test_reset_and_limits(self):
        for _ in range(80):
            self.sweep(-2., -0.7)
        a = self.c.snapshot(self.t)
        self.assertEqual(len(a['points']), 100)
        self.assertLessEqual(a['segments'], 33)
        self.c.add(self.t+.1, 8., 0., 0.)
        self.assertEqual(self.c.snapshot(self.t+.1)['segments'], 0)
        self.assertEqual(self.c.snapshot(self.t+.1)['hits'], 0)


if __name__ == '__main__':
    unittest.main()
