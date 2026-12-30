"""No Maix, network or live hardware required."""
from types import SimpleNamespace
import json
import math
import unittest
from coverage63 import Coverage, STEP
from closure63 import Checklist
from outline68 import snapshot, draw

def fixture():
    return SimpleNamespace(mode='VIO',epoch=0,epoch_changes=0,state64='TRACK',
        coverage=Coverage(),imu_cov=Coverage(),check=Checklist(),laser=True,
        room68='办公室',ai68={},errors=0,pending=False,active_received=0,
        archived_pending=0,pose_lost=None,last_sample=0)

def sample(g,x,y):
    t=g.last_sample+.2
    g.coverage.add(t,0.,0.,math.atan2(y,x),x,y)
    g.last_sample=t
    g.check.update(t,'VIO',g.coverage.snapshot(t))

def pair(g):
    for x in [-1.5,-1.3,-1.1,-.9,-.7,.7,.9,1.1,1.3,1.5]:
        sample(g,x,2.)

class Outline(unittest.TestCase):
    def test_unlocated(self):
        g=fixture()
        pair(g)
        g.mode='IMU'
        for i in range(12):
            g.imu_cov.add(i,0.,0.,STEP*i)
        g.last_sample=11
        s=snapshot(g)
        self.assertEqual((s['mode'],s['sectors']),('heading',12))
        self.assertLessEqual(s['score'],24)
        self.assertFalse(s['geometry']['lines'])
        self.assertIsNone(s['geometry']['pose'])
        self.assertTrue(s['todo'])
    def test_discontinuity(self):
        g=fixture()
        pair(g)
        for state in ('LOST','INIT','PLACE'):
            g.state64=state
            self.assertNotEqual(snapshot(g)['mode'],'outline')
        g.state64='TRACK'
        g.last_sample+=2.9
        self.assertFalse(snapshot(g)['geometry']['lines'])
        g.archived_pending=3
        g.epoch_changes=1
        self.assertGreaterEqual(snapshot(g)['pending'],3)
    def test_hole(self):
        g=fixture()
        pair(g)
        s=snapshot(g)
        self.assertEqual((s['mode'],s['segments'],s['holes']),('outline',2,1))
        self.assertEqual(s['cue'],'wall_left')
        self.assertEqual(len(s['geometry']['lines']),2)
        self.assertEqual(len(s['geometry']['gaps']),1)
        self.assertGreater(s['geometry']['lines'][1][2]-s['geometry']['lines'][0][0],1.)
        self.assertEqual(sum(s['parts'].values()),s['score'])
        for x in [-.6,-.4,-.2,0.,.2,.4,.6]:
            sample(g,x,2.)
        self.assertEqual(snapshot(g)['holes'],0)
        self.assertEqual(s['holes'],1)
    def test_no_fake_geometry(self):
        g=fixture()
        for i in range(50):sample(g,0.,1.)
        self.assertEqual(snapshot(g)['segments'],0)
        self.assertLess(snapshot(g)['score'],10)
        g.laser=False
        self.assertEqual(snapshot(g)['mode'],'heading')
    def test_data_gate_beats_ai(self):
        g=fixture()
        g.ai68=dict(issue='clear',target='door',complete='yes',confidence=.98)
        g.active_received=1
        d=snapshot(g)
        self.assertLess(d['score'],30)
        self.assertTrue(d['todo'])
    def test_missing_window(self):
        g=fixture()
        for i in range(10):sample(g,-1.+i*.18,2.)
        g.active_received=1
        g.ai68=dict(target='window',issue='cut',complete='partial',edge='top',confidence=.9)
        g.check.observe(17,0.,g.ai68,None)
        d=snapshot(g)
        self.assertEqual(d['cue'],'window')
        self.assertIn('窗',d['reason'])
        self.assertIn('上沿',d['reason'])
        self.assertGreaterEqual(d['pending'],1)
        self.assertEqual(d,json.loads(json.dumps(d,allow_nan=False)))
    def test_sweep_every_direction_is_not_a_verified_room(self):
        g=fixture()
        for side in range(4):
            angle=side*math.pi/2
            for k in range(-9,10):
                x,y=2.,k*.2
                sample(g,x*math.cos(angle)-y*math.sin(angle),x*math.sin(angle)+y*math.cos(angle))
        s=snapshot(g)
        self.assertEqual(s['sectors'],12)
        self.assertGreaterEqual(s['faces'],4)
        self.assertEqual(s['score'],75)
        self.assertTrue(s['todo'])
        self.assertFalse(s['metric_verified'])
        g.ai68=dict(target='window',issue='blur',complete='yes',edge='top',confidence=.98)
        g.active_received=4
        self.assertEqual(snapshot(g)['parts']['ai'],0)
        g.ai68['issue']='clear'
        self.assertEqual(snapshot(g)['parts']['ai'],12)
        self.assertEqual(snapshot(g)['parts']['review'],0)
    def test_bad_snapshot_draws_a_message(self):
        labels=[]
        hud=SimpleNamespace(draw_rect=lambda *a,**k:None)
        draw(hud,(4,4,180,155),dict(mode='waiting'),list(range(9)),lambda *a,**k:labels.append(a[2]))
        self.assertTrue(labels)
    def test_box_bounds(self):
        g=fixture()
        pair(g)
        for rect in [(10,15,180,155),(18,100,604,260)]:
            rx,ry,rw,rh=rect
            for state in ('VIO','IMU','等待'):
                g.mode=state
                g.imu_cov.add(2,0.,0.,-.1)
                g.last_sample=2.
                s=snapshot(g)
                def point(x,y):
                    self.assertTrue(rx<=x<rx+rw and ry<=y<ry+rh,(x,y,rect))
                    self.assertTrue(isinstance(x,int) and isinstance(y,int))
                def box(x,y,w,h):
                    point(x,y)
                    point(x+w-1,y+h-1)
                def label(hud,r,*args,**kw):box(*r)
                def line(x,y,u,v,*args,**kw):point(x,y);point(u,v)
                hud=SimpleNamespace(draw_rect=lambda x,y,w,h,*a,**kw:box(x,y,w,h),draw_line=line)
                draw(hud,rect,s,list(range(9)),label)

if __name__=='__main__':unittest.main()


