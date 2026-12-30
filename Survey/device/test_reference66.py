"""P6.9 regression tests with inert pose and packet fixtures."""
import math,unittest
from pathlib import Path
from guard64 import ID
from backfill66 import exact, gate
from vio66 import IMU, debias_imu, normalized, overlap_fit, rot, VIO_CFG, LiveLocalVIO,SHIFT_MS,REFINE_OFFSET

class Geometry66(unittest.TestCase):
    def test_backfill_must_hit_exactly_one_exposure(self):
        ts=[10**9,1033300000,1066600000]
        self.assertEqual(exact(ts,ts[1]+480),ts[1])
        with self.assertRaises(ValueError):exact(ts,ts[1]+9900)
        with self.assertRaises(ValueError):exact([ts[0],ts[0]+1000],ts[0])
    def test_backfill_checks_both_position_and_rotation(self):
        ref=ID,(1.,2.,3.)
        self.assertTrue(gate(ref,(ID,(1.0002,2.,3.))))
        self.assertFalse(gate(ref,(ID,(1.01,2.,3.))))
        self.assertFalse(gate(ref,(rot(0.,0.,math.sin(.03),math.cos(.03)),ref[1])))
    def test_bias_correction_is_non_destructive(self):
        row=(87654321,11,-.103,9.54165,.037,.1,.25,-.3)
        payload=IMU.pack(*row)*3
        corrected=debias_imu(payload)
        self.assertEqual(payload,IMU.pack(*row)*3)
        self.assertEqual(debias_imu(payload),corrected)
        self.assertEqual(len(corrected),len(payload))
        for sample in IMU.iter_unpack(corrected):
            self.assertEqual(sample[:2],row[:2])
            self.assertEqual(sample[5:],IMU.unpack(payload[:IMU.size])[5:])
            for x,y in zip(sample[2:5],(0.,9.80665,0.)):self.assertAlmostEqual(x,y,places=5)
    def test_matching_profile(self):
        root=Path(VIO_CFG).parent
        self.assertEqual(root,Path(__file__).resolve().parent)
        cfg=Path(VIO_CFG).read_text('utf8')
        self.assertIn('calib_cam_timeoffset: '+str(REFINE_OFFSET).lower(),cfg)
        self.assertIn('init_dyn_use: false',cfg)
        self.assertIn('timeshift_cam_imu: %.6f'%(SHIFT_MS*.001),(root/'kalibr_imucam_chain.yaml').read_text('utf8'))
        self.assertTrue((root/'kalibr_imu_chain.yaml').exists())
    def test_overlap_rejects_latest_outlier(self):
        obs=[(i*.07,(ID,(2.,3.,4.))) for i in range(5)]
        self.assertEqual(overlap_fit(obs)[0][1],(2.,3.,4.))
        self.assertIsNone(overlap_fit(obs[:4]))
        for point in [(2.031,3.,4.),(math.nan,3.,4.)]:
            self.assertIsNone(overlap_fit(obs[:-1]+[(.28,(ID,point))]))
        self.assertIsNone(overlap_fit(obs[:-1]+[(.67,obs[-1][1])]))
        self.assertIsNone(overlap_fit(obs[:-1]+[obs[-2]]))
    def test_rotation_disagreement(self):
        a=.03
        outlier=rot(0.,0.,math.sin(a),math.cos(a))
        obs=[(i*.07,(ID,(.05,0.,0.))) for i in range(4)]
        self.assertIsNone(overlap_fit(obs+[(.28,(outlier,(.05,0.,0.)))]))
        with self.assertRaises(ValueError):normalized(((1,0,0),(0,1,0),(0,0,-1)))
    def test_same_sequence_when_playing_back_fast(self):
        def schedule(lag):
            v=LiveLocalVIO({})
            v.generation=1
            v.origin=10**9
            sent=[]
            def send(k,t,b,still):
                if k==5:
                    v.last_sent=t
                    sent.append(t)
            v._write=send
            for i in range(250):
                t=v.origin+round(i*1e9/30.)
                v.last_in=t+lag
                v.last_pose_ns=t-100000000
                v._consume(1,t,IMU.pack(t,i,0,9.54,0,.0158,-.0003,.9 if 90<i<135 else -.0115))
                v._consume(5,t,(640,480,i,9971,22,b''))
            self.assertGreater(len(sent),100)
            return sent
        self.assertEqual(schedule(0),schedule(5000000000))
