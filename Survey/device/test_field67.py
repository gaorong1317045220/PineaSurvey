"""P6.9 pure-policy and packet tests. No network, keys, sound or hardware."""
from types import SimpleNamespace
from tempfile import TemporaryDirectory
from pathlib import Path
from unittest import TestCase
from unittest.mock import patch
import json
import field67 as f
import hud67
from vio66 import LiveLocalVIO,IMU,NS

class FieldPolicy(TestCase):
    def test_health(self):
        self.assertFalse(f.preflight(800,True,True,{}))
        for space,imu,ack in [(40,True,{}),(-1,True,{}),(800,False,{}),(800,True,{'iLD:0':True})]:
            self.assertTrue(f.preflight(space,imu,True,ack))
        self.assertTrue(f.acknowledged({'iLD:0':True,'iHALT':True}))
    def test_confirmation(self):
        u,ok=f.confirm(0.,13.)
        self.assertFalse(ok)
        self.assertEqual(f.confirm(u,13.08),(18.,False))
        self.assertEqual(f.confirm(u,13.96),(0.,True))
        self.assertFalse(f.confirm(u,18.)[1])
        self.assertFalse(f.confirm(0.,31.,4.)[1])
    def test_save_truth(self):
        d=dict(saved=[700,4500,355])
        ack={'iHALT':True,'iLD:0':True}
        self.assertTrue(f.summary(d,True,ack)[1])
        self.assertFalse(f.summary(d,True,{'iHALT':True})[1])
        self.assertFalse(f.summary(dict(d,saved=[700,4500,0]),True,ack)[1])
        for k in ('dropped','imu_loss','l1_loss','write_error','quality_error','stop_cause'):
            self.assertFalse(f.summary(dict(d,**{k:1}),True,ack)[1])
    def test_only_valid_ips(self):
        with patch.object(f.socket,'if_nameindex',return_value=[(1,'lo')]):
            self.assertNotIn('Wi-Fi',f.net_label())
    def test_minimum_button_size_and_separation(self):
        for weights in ((.21,.36,.27,.16),(.28,.19,.21,.32)):
            btn=hud67.slots(640,480,weights)
            self.assertEqual(btn[-1][0]+btn[-1][2],632)
            for x,y,w,h in btn:
                self.assertGreaterEqual(w,90)
                self.assertGreaterEqual(h,56)
                self.assertLess(y+h,480)
            for a,b in zip(btn,btn[1:]):self.assertGreaterEqual(b[0]-a[0]-a[2],8)
    def test_pressure_confirmation_and_release(self):
        c=f.Cadence()
        self.assertEqual(c.step(0,800,65,1),2)
        self.assertEqual(c.step(NS,800,65,33),5)
        self.assertEqual(c.step(2*NS,20,75,2),5)
        self.assertEqual(c.step(3*NS,20,75,2),5)
        for i in range(34,100):c.step(i*NS//10,25,95,4)
        self.assertEqual(c.floor,2)
    def test_keep_non_visual_sensors_under_pressure(self):
        v=LiveLocalVIO({})
        v.origin=NS
        v.generation=1
        sent=[]
        v._write=lambda k,t,b,still:sent.append(k)
        v._in_q=SimpleNamespace(qsize=lambda:98)
        for i in range(300):
            t=NS+round(i*NS/30.)
            v.last_in=t+800000000
            v.last_pose_ns=t-100000000
            v._consume(1,t,IMU.pack(t,i,0,9.54,0,0.,0.,0.))
            v._consume(4,t,b'')
            v._consume(5,t,(640,480,i,5000,30,b''))
        self.assertEqual([sent.count(k) for k in [1,4,5]],[300,300,60])
        self.assertEqual(v.c['images'],300)
    def test_pre_gap_history_cannot_be_used_to_reinitialize(self):
        v=LiveLocalVIO({})
        v.origin=v.now=NS
        v.last_in=9*NS
        v.overrun.set()
        v._consume(1,2*NS,IMU.pack(2*NS,0,0,9.8,0,0,0,0))
        v._consume(1,7*NS,IMU.pack(7*NS,0,0,9.8,0,0,0,0))
        self.assertTrue(v.wait)
        self.assertFalse(v.history)
        self.assertEqual(v.c['discarded_pre_gap'],2)
        self.assertEqual(v.c['losses'],1)
        self.assertEqual(v.loss_cause,'overflow')
    def test_distinct_hints(self):
        msgs=[]
        for k in ('overflow','jump','imu_gap','camera_gap','timeout'):
            v=SimpleNamespace(guard63=SimpleNamespace(lost_at=1.),loss_cause=k)
            msgs.append(f.HINTS[f.issue(v)][0])
        self.assertEqual(len(set(msgs)),len(msgs))
    def test_slow_not_repeated_when_queue_lost(self):
        import p63_guide
        from threading import Lock
        with TemporaryDirectory() as tmp,patch.object(p63_guide.subprocess,'Popen') as proc:
            proc.return_value.poll.return_value=0
            g=p63_guide.Guide(tmp,False,False,None,start=0.)
            v=SimpleNamespace(guard63=SimpleNamespace(lost_at=10.),loss_cause='overflow',
                              _lock=Lock(),state64='LOST',epoch63=1)
            for t in range(10,150):
                g.feed(t,t,t*NS,b'',v,[],(1.,0.,0.))
            self.assertIn('队列',g.hud())
            g.stop()
            cues=[r['cue'] for r in map(json.loads,(Path(tmp)/'coverage_p63.jsonl').read_text('utf8').splitlines()) if r['event']=='cue']
            self.assertNotIn('slow',cues)
            self.assertLessEqual(cues.count('hold'),2)
