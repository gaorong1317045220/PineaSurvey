"""P6.9 motion and backpressure regressions. No live sensor access."""
from unittest import TestCase
from unittest.mock import patch
from threading import Event
from guard64 import ID, IDENTITY, Health,Consensus
from vio66 import LiveLocalVIO, BASE, NS
from sensor63 import FrameSender

class Pipeline(TestCase):
    def test_delivery_survives_backpressure(self):
        gate=Event()
        received=[]
        class Sender:
            def sendall(self,data):
                gate.wait(2)
                received.append(data)
        tx=FrameSender(Sender())
        seq=[bytes([x])*100 for x in range(40)]
        for b in seq:tx.put(b)
        self.assertFalse(received)
        gate.set()
        tx.close()
        self.assertEqual(received,seq)

    def test_failed_sender(self):
        class Sender:
            def sendall(self,b):raise BrokenPipeError()
        tx=FrameSender(Sender())
        tx.put(b'test')
        self.assertTrue(tx.failed.wait(1))
        with self.assertRaises(BrokenPipeError):tx.put(b'next')
        tx.close()

    def test_sustained_stillness_and_release(self):
        v=LiveLocalVIO({})
        v.reference=True
        with patch('vio66.still_pair',side_effect=[True,True,False]):
            self.assertFalse(v._rest_gate(NS,b'key',IDENTITY,True))
            self.assertFalse(v._rest_gate(NS+230000000,b'a',IDENTITY,True))
            self.assertTrue(v._rest_gate(NS+460000000,b'b',(ID,(.012,0,0)),True))
            self.assertEqual(v.T[1],(-.012,0.,0.))
            self.assertFalse(v._rest_gate(NS+700000000,b'moved',(ID,(.035,0,0)),True))
            self.assertFalse(v.rest)
            self.assertFalse(v._rest_gate(2*NS,b'gyro',IDENTITY,False))

    def test_unknown_texture_and_translation(self):
        for decision in (None,False):
            v=LiveLocalVIO({})
            v.reference=True
            with patch('vio66.still_pair',return_value=decision):
                for i in range(10):
                    self.assertFalse(v._rest_gate(NS+i*250000000,b'img',(ID,(.012*i,0.,0.)),True))
            self.assertEqual(v.T,IDENTITY)

    def test_large_step_never_held(self):
        v=LiveLocalVIO({})
        v.reference=True
        with patch('vio66.still_pair',return_value=True):
            for i in range(3):v._rest_gate(NS+i*240000000,b'a',IDENTITY,True)
            self.assertFalse(v._rest_gate(NS+530000000,b'b',(ID,(.08,0.,0.)),True))

    def test_release_preserves_translation_between_visual_checks(self):
        for by_image in (True,False):
            v=LiveLocalVIO({})
            v.reference=True
            with patch('vio66.still_pair',side_effect=[True,True,False]):
                for ms,x in ((0,0),(240,0),(480,.005),(550,.020),(620,.035)):
                    v._rest_gate(NS+ms*1000000,b'key',(ID,(x,0.,0.)),True)
                self.assertAlmostEqual(v.T[1][0],-.035)
                self.assertFalse(v._rest_gate(NS+720000000,b'new',(ID,(.05,0.,0.)),by_image))
                self.assertAlmostEqual(v.T[1][0],-.005)
                self.assertAlmostEqual(v.T[1][0]+.05,.045)
                self.assertFalse(v.rest)

    def test_turn_cadence_has_a_bounded_budget(self):
        v=LiveLocalVIO({})
        v.thin=True
        v.last_imu=NS
        self.assertEqual(v._stride(NS,220000000,300000000),2)
        v.turn_until=NS+180000000
        self.assertEqual(v._stride(NS,220000000,300000000),3)
        self.assertEqual(v._stride(NS,540000000,300000000),3)
        self.assertEqual(v._stride(NS+140000000,220000000,300000000),2)

    def test_burst_does_not_change_later_frame_phase(self):
        from vio66 import IMU
        def run(burst):
            v=LiveLocalVIO({})
            v.origin=NS
            v.generation=1
            selected=[]
            def record(k,t,data,still):
                if k==5:
                    selected.append(data[2])
                    v.last_sent=t
            v._write=record
            for i in range(180):
                t=NS+round(i*NS/30)
                gyro=1.3 if 20<i<110 else .0158
                v.last_pose_ns=t-50000000
                v.last_in=max(v.last_in,t+(730000000 if burst and 42<=i<70 else 0))
                v._consume(1,t,IMU.pack(t,i,0,9.54,0,gyro,-.0003,-.0115))
                v._consume(5,t,(640,480,i,9999,20,b''))
            self.assertEqual(v.c['images'],180)
            self.assertEqual(v.c['imu'],180)
            self.assertTrue(all(j-i>=2 for i,j in zip(selected,selected[1:])))
            return selected
        steady,burst=run(False),run(True)
        self.assertEqual(burst,steady)
        self.assertEqual([i for i in steady if i>=100],[i for i in burst if i>=100])

    def test_no_future_imu_vote_for_backlogged_image(self):
        v=LiveLocalVIO({})
        v.origin=NS
        v.last_imu=v.now=2*NS
        v._write=lambda *args:None
        for i in range(2):v._consume(5,NS+i*30000000,(640,480,i,9999,20,b''))
        self.assertFalse(v.history[-1][-1])

    def test_failover_only_in_early_continuous_history(self):
        for reason,allowed in [('jump',True),('imu_gap',False),('camera_gap',False),('overflow',False)]:
            v=LiveLocalVIO({})
            v.origin=NS
            v.generation=1
            v.last_accept=11*NS
            v.now=12*NS
            v.guard63.lost_at=11.1
            v.history.append((1,NS,b'',False))
            v._lose(reason)
            self.assertEqual(bool(v.seed),allowed)
            if allowed:
                v.wait=False
                v._lose(reason)
                self.assertEqual(v.seed,0)

    def test_gyro_release_and_single_acceleration_outlier(self):
        from vio66 import IMU
        v=LiveLocalVIO({})
        v.origin=v.now=NS
        v._write=lambda *args:None
        for i in range(110):
            t=NS+i*4800000
            ay=9.21 if i==106 else 9.54
            v._consume(1,t,IMU.pack(t,i,0,ay,0,.0158,-.0003,-.0115))
        self.assertTrue(v.history[-1][-1])
        t+=4800000
        v._consume(1,t,IMU.pack(t,110,0,9.54,0,.15,0.,0.))
        self.assertFalse(v.history[-1][-1])

    def test_overlap_must_still_agree_at_boundary(self):
        v=LiveLocalVIO({})
        v.generation=1
        v.origin=v.first=NS
        v.health=Health()
        v.rewind=Consensus()
        v.now=2*NS
        v.last_accept=NS+800000000
        for i in range(10):
            u=NS+i*100000000
            v.frames.append((u,b'x',False))
            v.old[u]=(ID,(.2 if i<7 else .55,.3,0))
            v._pose('POSE %.6f 0 0 0 0 0 0 1 20 32.3'%(BASE+.1*i))
        self.assertFalse(v.reference)
        self.assertEqual(v.state64,'LOCAL')
        self.assertFalse(v.c['aligned_overlap'])

    def test_still_warmup_preserves_motion_and_all_imu(self):
        from vio66 import IMU
        v=LiveLocalVIO({})
        v.origin=NS
        v.generation=0
        sent=[]
        v._write=lambda k,t,*args:sent.append((k,t))
        for i in range(150):
            t=NS+round(i*NS/30.)
            gyro=.35 if i>=120 else .0158
            v._consume(1,t,IMU.pack(t,i,0,9.54,0,gyro,-.0003,-.0115))
            v._consume(5,t,(640,480,i,9999,20,b''))
        self.assertEqual(sum(k==1 for k,_ in sent),150)
        self.assertEqual(sum(k==5 and t>=5*NS for k,t in sent),15)
        self.assertGreater(v.c['static_init_skips'],15)
        self.assertEqual(v.c['images'],150)

    def test_long_session_keeps_local_quiet_window(self):
        v=LiveLocalVIO({})
        v.origin=NS
        v.now=32*NS
        v.last_accept=31*NS
        for i in range(20,32):v.history.append((1,i*NS,b'',22<=i<=28))
        v._lose('pipe')
        self.assertEqual(v.seed,28*NS-2600000000)
        self.assertEqual(v.origin,NS)
