"""Small deterministic synthetic camera tests (no device, images, or network)."""
import unittest

import cv2 as cv
import numpy as np

try:
    from .anchors64 import AnchorBank
except ImportError:
    from anchors64 import AnchorBank


class TestAnchors(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.threads = cv.getNumThreads()
        cv.setNumThreads(1)
        cls.tex = cls.texture(1)

    @classmethod
    def tearDownClass(cls):
        cv.setNumThreads(cls.threads)

    @staticmethod
    def texture(seed):
        rng = np.random.default_rng(seed)
        a = rng.integers(0, 256, size=(480, 960), dtype='uint8')
        return cv.GaussianBlur(a, (3, 3), .8)

    @classmethod
    def frame(cls, x, planar=False):
        # Parallel camera moving at x/260 metres. Two depths, 2 m and 4 m.
        y = x if planar else x // 2
        return np.vstack([cls.tex[:240, 160+x:800+x], cls.tex[240:, 160+y:800+y]])

    def setUp(self):
        self.bank = AnchorBank([[520, 0, 320], [0, 520, 240], [0, 0, 1]], compact=False)

    def test_metric_relocalization(self):
        for i, x in enumerate((-80, 0, 80, 120)):
            self.assertTrue(self.bank.remember(i, self.frame(x), np.eye(3), [x/260., 0., 0.]))
        result = self.bank.query(6, self.frame(20))
        self.assertIsNotNone(result)
        self.assertEqual(result['kind'], 'pnp')
        self.assertTrue(result['metric'])
        self.assertLess(np.linalg.norm(np.subtract(result['p'], [20/260., 0., 0.])), .04)
        self.assertLess(np.linalg.norm(np.subtract(result['R'], np.eye(3))), .05)
        self.assertGreaterEqual(result['inliers'], 15)

    def test_planar_scene_preserves_nonmetric_status(self):
        for i, x in enumerate((-80, 0, 80, 120)):
            self.bank.remember(i, self.frame(x, True), np.eye(3), [x/260., 0., 0.])
        result = self.bank.query(6, self.frame(20, True))
        self.assertIsNotNone(result)
        self.assertEqual(result['kind'], 'place')
        self.assertFalse(result['metric'])

    def test_spurious_translation_without_parallax(self):
        for i in range(4):
            self.bank.remember(i, self.frame(0), np.eye(3), [.17*i, 0., 0.])
        result = self.bank.query(6, self.frame(0))
        self.assertEqual(result['kind'], 'place')
        self.assertFalse(result['metric'])
        self.assertTrue(all(not f['support'].any() for f in self.bank.frames))

    def test_unknown_unusable_and_noncausal(self):
        f = self.frame(0)
        empty = np.zeros_like(f)
        self.assertFalse(self.bank.remember(0, empty, np.eye(3), np.zeros(3)))
        self.assertFalse(self.bank.remember(0, f, np.eye(3), [np.nan, 0, 0]))
        self.assertTrue(self.bank.remember(1, f, np.eye(3), np.zeros(3)))
        self.assertFalse(self.bank.remember(1.5, f, np.eye(3), np.zeros(3)))
        self.assertIsNone(self.bank.query(1, f))
        self.assertIsNone(self.bank.query(2, empty))
        self.assertIsNone(self.bank.query(2, f[::2]))
        self.assertIsNone(self.bank.query(2, self.texture(2)[:, :640]))
        self.assertEqual(self.bank.query(2, f)['kind'], 'place')
        self.assertEqual(len(self.bank.frames), 1)

    def test_bounded_storage_and_shortlist_invalidation(self):
        for t in range(0, 72, 4):
            f = self.texture(t)[:, :640]
            self.assertTrue(self.bank.remember(t, f, np.eye(3), np.zeros(3)))
            if t in (32, 68):
                self.assertEqual(self.bank.query(t+1, f)['anchor_t'], t)
        self.assertEqual(len(self.bank.frames), 16)
        self.assertIsNone(self.bank.query(75, self.texture(0)[:, :640]))
        self.assertFalse(any(isinstance(a, np.ndarray) and a.shape == (480, 640)
                             for f in self.bank.frames for a in f.values()))


class TestCompactAnchors(TestAnchors):
    def setUp(self):
        self.bank = AnchorBank([[520, 0, 320], [0, 520, 240], [0, 0, 1]], compact=True)


if __name__ == '__main__':
    unittest.main()
