"""Offline guide state transitions. No network, keyring, speaker, L1 or camera."""
import json
import threading
import unittest
from types import SimpleNamespace
from unittest.mock import Mock

from test_guide63 import DOOR, IMAGE, Offline, guide, laser, vio
from pathlib import Path
from tempfile import TemporaryDirectory


class EpochGuide(Offline):
    def test_stale_measurement_cannot_be_refreshed_by_arrival(self):
        v=vio()
        v.last_pose_wall=5.
        v.last_frame_ns63=4100000000
        self.assertIsNone(guide.sample(v,[],5.01,None))

    def setUp(self):
        super().setUp()
        self.work=[]
        def later(target,daemon):
            return SimpleNamespace(start=lambda:self.work.append(target))
        self.replace(guide,'threading',SimpleNamespace(Thread=later,Event=threading.Event))
        self.ask=self.replace(guide.p63_map,'ask',Mock(return_value=dict(DOOR,issue='clear')))
        self.out=TemporaryDirectory()
        self.addCleanup(self.out.cleanup)
        self.opening=Mock()
        self.g=guide.Guide(self.out.name,True,True,self.opening,start=0.,calib={'cx':320.,'fx':512.})
        self.addCleanup(self.g.stop)
        self.v=vio()
        self.v.epoch63=0
        self.v.guard63=SimpleNamespace(lost_at=None)
        self.v.state64='TRACK'
        self.v.poses63=[]
        self.v.ranges63=[]

    def feed(self,t):
        self.clock.monotonic.return_value=t
        v=self.v
        v.pose_count+=1
        v.last_pose_wall=t-.12
        v.poses63.append((int(t*1e9),v.last_p_wc,v.last_R_wc,False,v.epoch63))
        ranges=[(sec,int(sec*1e9),mm) for sec,_,mm in laser(t)]
        self.g.feed(t,int(t*10),int(t*1e9),IMAGE,v,ranges,(1.,0.,0.))

    def lose(self,t):
        self.v.epoch63+=1
        self.v.guard63.lost_at=t
        self.v.state64='LOST'

    def logs(self,event):
        fp=Path(self.out.name)/'coverage_p63.jsonl'
        return [d for d in map(json.loads,fp.read_text(encoding='utf8').splitlines()) if d['event']==event]

    def test_archive_and_split_during_throttle(self):
        g=self.g
        self.feed(4.)
        self.ask.return_value=dict(DOOR,bbox=[380,0,620,850])
        self.work.pop()()
        self.feed(4.5)
        self.assertTrue(g.targets and g.waiting and g.check.items())
        self.assertEqual(g.view['hits'],2)
        g.check.holes.append([1,1,0,1,.9,0,2])
        self.lose(4.51)
        self.feed(4.52)  # normal guide work is throttled at ~10 Hz
        self.assertEqual(g.report()['epoch63'],1)
        self.assertEqual(g.report()['archived_pending'],2)
        self.assertEqual(g.report()['active_received'],0)
        self.assertEqual(g.report()['hits'],0)
        self.assertFalse(g.waiting or g.targets or g.check.items() or g.check.holes)
        self.assertEqual(self.logs('epoch_end')[0]['geometry']['hits'],2)
        self.assertEqual(self.logs('epoch_end')[0]['epoch63'],0)
        self.assertTrue(any('前段待核 2 项' in q for q in g.checklist()))
        self.v.state64='PLACE'
        self.feed(14.)
        self.assertEqual(g.mode,'IMU')
        self.assertEqual(g.requested,1)
        self.assertEqual(self.work,[])
        self.assertTrue(any('中断' in q for q in g.checklist()))
        self.v.state64='LOCAL'
        self.v.guard63.lost_at=None
        self.feed(14.2)
        self.assertIsNone(g.report()['pose_lost_s'])
        self.assertEqual(g.mode,'VIO')
        self.assertEqual(g.requested,2)
        self.assertEqual(len(self.logs('pose_recovered')),1)
        self.assertFalse(any('中断' in q for q in g.checklist()))
        g.stop()
        saved=json.loads((Path(self.out.name)/'coverage_p63.json').read_text(encoding='utf8'))
        self.assertEqual((saved['version'],saved['state64'],saved['archived_pending']),('P6.9','LOCAL',2))
        self.assertEqual(self.logs('stop')[0]['epoch63'],1)

    def test_inflight_reply_does_not_match_new_pose(self):
        self.feed(5.)
        self.work.pop()()
        self.lose(5.2)
        self.v.state64='RELOC'
        self.v.guard63.lost_at=None
        self.feed(5.5)  # a fast recovery need not be visible to the UI
        g=self.g
        self.assertFalse(g.pending or g.targets or g.check.items())
        self.assertEqual((g.requested,g.received,g.map_discarded),(1,0,1))
        self.assertEqual(self.logs('map_discarded')[0]['source_epoch'],0)
        self.assertEqual(g.view['hits'],0)
        self.feed(5.7)
        self.assertEqual(g.view['hits'],0)  # pre-split sample in the 3-range cluster
        self.feed(5.9)
        self.assertEqual(g.view['hits'],1)
        self.opening.assert_not_called()

    def test_preempted_network_worker(self):
        self.feed(5.)
        self.lose(5.2)
        self.work.pop()()  # old request wakes before UI can see the reset
        self.ask.assert_not_called()
        self.feed(5.4)
        self.assertEqual(self.g.map_discarded,1)
        self.assertEqual(self.g.requested,1)
        self.g.privacy_off()
        self.v.guard63.lost_at=None
        self.v.state64='LOCAL'
        self.feed(16.)
        self.assertFalse(self.g.cloud)
        self.assertEqual(self.work,[])

    def test_gates_override_stale_initialized_flag(self):
        v=self.v
        for state in ('INIT','LOST','PLACE'):
            v.state64=state
            self.assertIsNone(guide.sample(v,laser(10.),10.,7,0))
        v.state64='LOCAL'
        self.assertIsNone(guide.sample(v,laser(10.),10.,7,1))
        v.guard63.lost_at=9.9
        self.assertIsNone(guide.sample(v,laser(10.),10.,7,0))
        v.guard63.lost_at=None
        self.assertIsNotNone(guide.sample(v,laser(10.),10.,7,0))

    def test_new_world_during_checklist(self):
        self.feed(5.)
        self.g.offer(6.)
        self.lose(6.2)
        self.feed(6.3)
        self.assertTrue(self.g.review)
        self.g.resume(8.)
        self.v.guard63.lost_at=None
        self.v.state64='LOCAL'
        self.feed(8.4)
        self.v.state64='RELOC'
        self.v.epoch63+=1
        self.feed(8.6)
        self.assertEqual(self.g.report()['epoch_changes'],2)
        self.assertEqual(self.g.view['hits'],0)
        self.assertEqual(self.g.requested,1)
        self.assertEqual([d['epoch63'] for d in self.logs('epoch_end')],[0,1])


if __name__=='__main__':
    unittest.main()
