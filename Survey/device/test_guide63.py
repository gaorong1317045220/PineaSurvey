"""Offline tests. No network, real key file, Maix APIs, audio or sleeps."""
import json
import math
import sys
import tempfile
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parent))
try:
    import p63_guide as guide
    import p63_map as api
finally:
    sys.path.pop(0)


DOOR = dict(target='door', issue='cut', edge='top', confidence=0.96)
IMAGE = b'fake jpeg'


class Offline(unittest.TestCase):
    def replace(self, obj, attr, new):
        override = patch.object(obj, attr, new)
        self.addCleanup(override.stop)
        return override.start()

    def setUp(self):
        self.key = self.replace(api, 'KEY', Mock())
        self.key.read_text.return_value = 'mock-only'
        self.connect = self.replace(api.http.client, 'HTTPSConnection', Mock())
        self.clock = self.replace(guide, 'time', Mock())
        self.clock.monotonic.return_value = 0.
        self.popen = self.replace(guide.subprocess, 'Popen', Mock())
        self.popen.return_value.poll.return_value = 0


class Protocol(Offline):
    def test_json(self):
        self.assertEqual(api.parse(json.dumps(DOOR)), DOOR)
        bad = [dict(target='lamp'), dict(issue='jump'), dict(edge='front'),
               dict(confidence=-.01), dict(confidence=True), dict(confidence=1.1), dict(confidence=math.nan)]
        for changes in bad:
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                api.parse(json.dumps(dict(DOOR, **changes)))
        with self.assertRaises(ValueError):
            api.parse('no object')
        self.assertIsNone(guide.action(dict(DOOR, confidence=.32)))
        self.assertIsNone(guide.action(dict(DOOR, issue='unknown')))
        self.assertEqual(guide.action(dict(DOOR, target='window', issue='glare')), 'glass')

    def test_one_image_only(self):
        conn = self.connect.return_value
        response = conn.getresponse.return_value
        response.status = 200
        response.read.return_value = json.dumps({
            'choices': [{'message': {'content': json.dumps(DOOR)}}]}).encode()
        result = api.ask(IMAGE, {'gap':False,'unseen':True}, threading.Event())
        self.assertEqual(result, DOOR)
        self.assertTrue(self.connect.call_args.kwargs['context'].check_hostname)
        self.assertEqual(conn.request.call_count, 1)
        method, path, data = conn.request.call_args.args[:3]
        self.assertEqual(method, 'POST')
        self.assertEqual(path, '/v1/chat/completions')
        parts = json.loads(data)['messages'][0]['content']
        self.assertEqual([p['type'] for p in parts], ['image_url','text'])
        self.assertNotIn(b'mock-only', data)
        conn.close.assert_called_once()

    def test_cancel_and_no_retry(self):
        cancelled = threading.Event()
        cancelled.set()
        state = {'gap':True,'unseen':True}
        conn = self.connect.return_value
        self.assertEqual(api.ask(IMAGE, state, cancelled), {'error':'cancelled'})
        conn.request.assert_not_called()
        cancelled.clear()
        conn.getresponse.return_value.status = 429
        self.assertEqual(api.ask(IMAGE, state, cancelled), {'error':'http_429'})
        self.assertEqual(conn.request.call_count, 1)


def vio():
    return SimpleNamespace(_lock=threading.Lock(), initialized=True, health_warn=False,
                           pose_count=8, last_pose_wall=9.85, last_p_wc=(1.,2.,0.),
                           last_R_wc=((0.,0.,1.),(1.,0.,0.),(0.,1.,0.)),
                           p0_c=(0.,0.,0.), u_c=(0.,0.,1.))


def laser(now):
    return [(now-d,i,2500) for i,d in enumerate((.15,.10,.05))]


class Geometry(Offline):
    def test_range_and_pose_gate(self):
        v = vio()
        points = laser(10.)
        self.assertEqual(guide.sample(v, points, 10., 7), (8,1.,2.,0.,3.5,2.))
        self.assertEqual(guide.sample(v, points, 10., 8)[-2:], (None,None))
        for recent in (points[-2:], laser(9.), points[:2]+[(9.95,2,4000)]):
            self.assertEqual(guide.sample(v, recent, 10., 7)[-2:], (None,None))
        v.u_c = (0.,1.,0.)
        self.assertEqual(guide.sample(v, points, 10., 7)[-2:], (None,None))
        self.assertIsNone(guide.sample(v, points, 11., 7))
        v.health_warn = True
        self.assertIsNone(guide.sample(v, points, 10., 7))
        v.health_warn = False
        v.last_p_wc = (math.nan,0.,0.)
        self.assertIsNone(guide.sample(v, points, 10., 7))


class Session(Offline):
    def setUp(self):
        super().setUp()
        # Capture workers without starting any native thread. Tests decide
        # exactly when the network reply becomes visible to the sensor loop.
        self.work = []
        def capture(target, daemon):
            return SimpleNamespace(start=lambda:self.work.append(target))
        self.replace(guide, 'threading', SimpleNamespace(Thread=capture, Event=threading.Event))
        self.ask = self.replace(api, 'ask', Mock(return_value=DOOR.copy()))
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        self.out = Path(d.name)
        self.opening = Mock()
        self.g = guide.Guide(self.out, True, True, self.opening, start=0.)
        self.addCleanup(self.g.stop)

    def feed(self, t, heading=0.):
        self.clock.monotonic.return_value = t
        self.g.feed(t, int(t*10), int(t*1e9), IMAGE, None, laser(t),
                    (math.cos(heading), math.sin(heading), 0.))

    def reply(self, t, heading=0.):
        self.work.pop(0)()
        self.feed(t, heading)

    def events(self, event):
        records = (self.out/'coverage_p63.jsonl').read_text(encoding='utf8').splitlines()
        return [d for d in map(json.loads,records) if d['event']==event]

    def test_limit_and_one_pending(self):
        self.assertEqual(guide.MAX_CALLS, 8)
        self.feed(4.)
        self.feed(16.)
        self.assertEqual(len(self.work), 1)
        for t in range(17, 100):
            if self.work:
                self.reply(t)
            else:
                self.feed(t)
        self.assertEqual((self.ask.call_count,self.g.requested,self.g.received), (5,5,5))
        self.g.offer(100.)
        self.feed(101.)
        self.assertEqual(self.ask.call_count,5)
        self.g.resume(102.)
        for t in range(103,150):
            if self.work:self.reply(t)
            else:self.feed(t)
        self.assertEqual((self.ask.call_count,self.g.requested,self.g.received), (8,8,8))
        self.assertEqual(len(self.events('map_attempt')), 8)
        self.assertEqual(self.g.mode,'IMU')
        self.assertEqual(self.g.view['hits'],0)
        self.key.read_text.assert_not_called()
        self.connect.assert_not_called()

    def test_stale_or_rotated_no_live_cue(self):
        self.ask.return_value = dict(DOOR, issue='clear')
        self.feed(4.)
        self.reply(10.5)
        self.feed(15.)
        self.reply(16., heading=1.4)
        self.assertEqual([d['fresh'] for d in self.events('map_response')],[False,False])
        self.assertFalse(any(d['source']=='面壁' for d in self.events('cue')))
        self.opening.assert_not_called()

    def test_queued_prompt_cancelled_after_turn(self):
        self.feed(3.5)
        self.reply(4.)
        self.assertIsNotNone(self.g.waiting)
        self.feed(5.2, heading=1.5)
        self.assertIsNone(self.g.waiting)
        self.assertFalse(any(d['source']=='面壁' for d in self.events('cue')))

    def test_fresh_and_busy(self):
        self.ask.return_value = dict(DOOR, issue='clear')
        self.feed(4.)
        self.reply(5.4)
        self.opening.assert_called_once()
        self.assertEqual(self.events('cue')[-1]['source'],'面壁')
        self.g.set_measuring_busy(True)
        self.feed(18.)
        self.assertEqual(self.work, [])

    def test_privacy_and_error(self):
        self.ask.return_value = {'error':'http_429'}
        self.feed(4.)
        self.reply(5.)
        self.assertTrue(self.g.cancel.is_set())
        self.assertFalse(self.g.cloud)
        self.feed(42.)
        self.assertEqual(self.work, [])
        self.assertEqual(self.g.errors,1)

    def test_switch_off_pending(self):
        self.feed(4.)
        self.g.privacy_off()
        self.reply(5.)
        self.assertFalse(self.events('map_response'))
        self.assertEqual(self.g.received,0)
        self.assertTrue(self.g.cancel.is_set())

    def test_stop_midflight(self):
        self.popen.return_value.poll.return_value = None
        self.popen.return_value.wait.return_value = -15
        self.feed(4.)
        self.g.stop()
        self.g.stop()
        self.assertTrue(self.g.cancel.is_set())
        self.popen.return_value.terminate.assert_called_once()
        self.reply(8.)
        self.opening.assert_not_called()
        self.assertEqual(len(self.events('stop')),1)
        self.assertEqual(self.popen.call_count,1)
        result = json.loads((self.out/'coverage_p63.json').read_text(encoding='utf8'))
        self.assertEqual((result['requested'],result['received'],result['played']),(1,0,0))


if __name__ == '__main__':
    unittest.main()
