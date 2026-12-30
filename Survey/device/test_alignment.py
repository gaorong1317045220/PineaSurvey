import threading, unittest, math
from types import SimpleNamespace
from closure63 import Checklist,align
import p63_map
class Revisit(unittest.TestCase):
    def test_at_source(self):
        R=((0,0,1),(-1,0,0),(0,-1,0))
        v=SimpleNamespace(poses63=[(1e9,(1.,0.,0.),R,False,0),(2e9,(5.,0.,0.),R,False,0)],
                          ranges63=[(t,2100) for t in (1054000000,1104000000,1154000000)],
                          u_c=(0,0,1),p0_c=(0,0,0),_lock=threading.Lock())
        self.assertIsNone(align(v,1.4e9,dict(fx=520,cx=320)))
        self.assertEqual(align(v,1e9,dict(fx=520,cx=320))['hit'],[3.1,0.])
        v.ranges63[-1]=(1154000000,4000)
        self.assertIsNone(align(v,1e9,dict(fx=520,cx=320))['hit'])
    def test_full_path(self):
        q=Checklist()
        def item(n,epoch,issue,box,y):
            pose=dict(epoch=epoch,x=0.,y=y,yaw=math.atan2(-y,3),fx=.8,cx=.5,hit=[3.,0.])
            data=dict(target='door',confidence=.97,edge='top' if issue=='cut' else 'none',issue=issue,bbox=box)
            return q.observe(n,3*n,data,pose)
        item(1,0,'cut',[380,0,620,850],0.)
        self.assertFalse(q.resolved(1))
        self.assertEqual(item(2,0,'clear',[380,44,620,850],.65)['status'],'closed')
        self.assertTrue(q.resolved(1))
        self.assertEqual(item(3,1,'clear',[380,44,620,850],.70)['status'],'review')
    def test_invalid_box(self):
        d=p63_map.parse('{"target":"door","issue":"cut","edge":"top","confidence":0.9,"bbox":[2,9,1,900]}')
        self.assertNotIn('bbox',d)
