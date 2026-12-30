"""Safety, recovery, time origin and isolation tests. Hardware-free."""
import math,unittest
from unittest.mock import patch
import numpy as np,cv2
from guard64 import Health,Consensus,transform,apply,ID,IDENTITY
from vio66 import LiveLocalVIO,BASE,NS,rot,still_pair

class Recovery(unittest.TestCase):
    def test_still_pair(self):
        img=np.random.default_rng(236).integers(0,256,size=(480,640),dtype=np.uint8)
        jpg=lambda a:cv2.imencode('.jpg',a)[1].tobytes()
        self.assertIs(still_pair(jpg(img),jpg(img)),True)
        self.assertIs(still_pair(jpg(img),jpg(np.roll(img,6,axis=1))),False)
        self.assertIsNone(still_pair(jpg(img*0),jpg(img*0)))

    def test_still_reanchor(self):
        v=LiveLocalVIO({})
        v.health=Health()
        v.stationary=b'anchor',IDENTITY
        p=(.10,.01,0)
        with patch('vio66.still_pair',return_value=True):
            for n in range(5):
                self.assertFalse(v._settle(n*70000000,ID,p,b'img',True))
            self.assertTrue(v._settle(350000000,ID,p,b'img',True))
            self.assertLess(math.dist(apply(v.T,ID,p)[1],(0,0,0)),1e-6)
            v.stationary=b'anchor',IDENTITY
            self.assertFalse(v._settle(NS,ID,(.60,0,0),b'img',True))
            self.assertEqual(v.failed,'stationary_drift')

    def test_constant_velocity_translation(self):
        v=LiveLocalVIO({})
        v.health=Health()
        v.stationary=b'anchor',IDENTITY
        with patch('vio66.still_pair',return_value=False):
            self.assertTrue(v._settle(NS,ID,(.13,0,0),b'img',True))
            self.assertEqual(v.T,IDENTITY)
            self.assertFalse(v.failed)

    def test_health(self):
        for t,p,r in [(1,(0,0,0),'clock'),(1.6,(0,0,0),'pose_gap'),
                      (1.1,(0,.5,0),'jump'),(1.1,(0,0,math.nan),'invalid_pose'),
                      (1.2,(.08,0,0),'stationary_drift')]:
            h=Health()
            q=(0,0,0,1)
            self.assertIsNone(h.update(1,(0,0,0),q,True))
            self.assertEqual(h.update(t,p,q,True),r)

    def test_metric_transform(self):
        local=(rot(0,0,.5,math.sqrt(.75)),(1,2,0))
        old=(ID,(4,5,1))
        T=transform(old,local)
        R,p=apply(T,*local)
        self.assertLess(math.dist(p,old[1]),1e-6)
        self.assertAlmostEqual(R[0][0],1)
        gate=Consensus()
        self.assertIsNone(gate.add(1,T,2,2))
        self.assertIsNone(gate.add(1,T,2,2))
        self.assertIsNone(gate.add(2,IDENTITY,2,2))
        self.assertIsNone(gate.add(3,(rot(1,0,0,0),T[1]),2,2))
        self.assertIsNone(gate.add(4,T,2,2))
        self.assertIsNotNone(gate.add(5,T,2,2))

    def test_lost_isolation_and_place(self):
        v=LiveLocalVIO({})
        v.initialized=True
        v.now=12*NS
        v.origin=NS
        v.poses63.append((0,)*5)
        v.ranges63.append((0,0))
        v.wall_xy.append((2.,2.))
        v._lose('jump')
        self.assertTrue(v.wait and v.health_warn)
        self.assertFalse(v.poses63 or v.ranges63 or v.wall_xy)
        ans=dict(metric=False,anchor_t=7,inliers=60,err=.3,R=ID,p=(5.,1.,0.))
        v._answer(10,None,ans)
        v._answer(11,None,ans)
        self.assertEqual(v.state64,'PLACE')
        self.assertIsNotNone(v.guard63.lost_at)
        self.assertFalse(v.initialized)
        v.wait=False
        v.pnp=Consensus()
        ans['metric']=True
        v._answer(10,IDENTITY,ans)
        self.assertFalse(v.reference)
        v._answer(11,IDENTITY,ans)
        self.assertTrue(v.reference)
        self.assertEqual(v.T[1],(5,1,0))
        self.assertEqual(v.epoch63,2)
        self.assertFalse(v.initialized)

    def test_origin_and_rewind(self):
        v=LiveLocalVIO({})
        v.generation=1
        v.origin=NS
        v.first=5*NS
        v.health=Health()
        v.rewind=Consensus()
        v.now=6*NS
        v.last_accept=5*NS+500000000
        v.reference=False
        for i in range(11):
            u=5*NS+100000000*i
            v.frames.append((u,b'x',False))
            v.old[u]=(ID,(.2,.3,0))
            raw='POSE %.6f 0 0 0 0 0 0 1 20 32.3'%(BASE+.1*i)
            v._pose(raw)
        self.assertTrue(v.reference)
        self.assertEqual(v.state64,'RELOC')
        self.assertEqual(v.last_frame_ns63,6*NS)
        self.assertEqual(v.last_p_wc,(.2,.3,0))
        self.assertEqual(v.pose_count,5)
        self.assertEqual(v.c['aligned_overlap'],1)

    def test_do_not_rewind_over_broken_input(self):
        for cause in ('jump','camera_gap','imu_gap','overflow'):
            v=LiveLocalVIO({})
            v.origin=NS
            v.now=13*NS
            v.last_accept=12*NS
            for i in range(1,13):v.history.append((1,i*NS,b'a',True))
            v._lose(cause)
            self.assertEqual(v.seed,0)
            self.assertFalse(v.history)
            self.assertTrue(v.wait)

    def test_rewind_preserves_original_sample_clock(self):
        v=LiveLocalVIO({})
        v.origin=NS
        v.now=13*NS
        v.last_accept=12*NS
        for i in range(1,13):v.history.append((1,i*NS,b'a',3<i<10))
        v._lose('exit')
        self.assertEqual(v.seed,NS)
        self.assertGreaterEqual(9*NS-v.seed,2.5*NS)
        self.assertEqual(len(v.history),12)
        self.assertEqual(v.epoch63,1)
        v._lose('exit')
        self.assertEqual(v.epoch63,1)

    def test_freshness_and_nonfinite_pose(self):
        v=LiveLocalVIO({})
        v.origin=v.first=NS
        v.health=Health()
        v.reference=True
        v.now=4*NS
        for i in range(7):
            v.frames.append((NS+i*100000000,b'',False))
            v._pose('POSE %.6f 0 0 0 0 0 0 1 5 3'%(BASE+.1*i))
        self.assertFalse(v.initialized)
        self.assertEqual(v.c['stale'],3)
        v.frames.append((NS+700000000,b'',False))
        v._pose('POSE %.6f nan 0 0 0 0 0 1 5 3'%(BASE+.7))
        self.assertEqual(v.failed,'invalid_pose')
        self.assertFalse(v.poses63)

    def test_image_gap_rejects_stale_before_write(self):
        v=LiveLocalVIO({})
        v.origin=NS
        v.last_cam=NS
        v.now=NS
        v._consume(5,2*NS,(640,480,1,10,20,b''))
        self.assertTrue(v.wait)
        self.assertEqual(v.c['camera_breaks'],1)
        self.assertEqual(v.c['vio_img_sent'],0)
        self.assertIsNone(v._proc)
