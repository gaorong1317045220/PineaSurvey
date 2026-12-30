import json,sys,unittest,time,struct,threading
from unittest.mock import MagicMock,patch
import survey_ui as ui,omni,hud67,assistant68,p63_guide,speech68
class Cases(unittest.TestCase):
 def test_screens(self):
  for weights in ((.236,.25,.204,.164,.146),(.20,.18,.197,.15,.273)):
   b=hud67.slots(640,480,weights)
   self.assertTrue(all(w>74 and h>=56 and 0<=x<x+w<=640 and 402<=y<y+h<480 for x,y,w,h in b))
   self.assertTrue(all(l[0]+l[2]<r[0] for l,r in zip(b,b[1:])))
 def test_zones(self):
  g=MagicMock(start=2,next_due=50)
  self.assertEqual(ui.change(1,g,113,124,18),2)
  self.assertEqual(g.next_due,17.5)
  g.log.assert_called_once_with(16,'zone_mark',label='走廊',seq=113,ts_ns=124)
  self.assertEqual(ui.room(3),'房间二')
 def test_independent_rooms(self):
  self.assertEqual([ui.room(ui.select(x,145,0))for x in (75,220,380,75)],['房间一','房间二','走廊','房间一'])
  self.assertEqual(ui.select(542,145,0),-2)
  self.assertTrue(all(ui.select(x,433,0)==-1 for x in range(640)))
 def test_request(self):
  raw=json.loads(omni.msg(1,bytes(64000),b'\xff\xd8img'))
  self.assertEqual(raw['type'],'input.append')
  self.assertEqual(len(raw['input']['video_frames']),1)
  self.assertFalse(json.loads(omni.prepare())['payload']['fc_duplex'])
  self.assertNotIn('tools',omni.prepare())
 def test_bad_audio(self):
  with self.assertRaises(ValueError):omni.msg(0,bytes(32000),b'\xff\xd8img')
  with self.assertRaises(ValueError):omni.f32(b'bad')
  with self.assertRaises(ValueError):omni.s16(struct.pack('<f',float('nan')))
 def test_audio(self):
  self.assertEqual(len(omni.f32(bytes(32000))),64000)
  self.assertEqual(len(omni.s16(bytes(96000))),48000)
 def test_no_command(self):
  out=omni.finish('请开启激光。',bytes(12000),1,2)
  self.assertEqual(assistant68.command(out['action'],True,True),'unknown')
 def test_coaching_stays_indoors(self):
  for bad in ['探出窗框','建议补拍窗外视角','往后退一步','开激光','墙高3.2米','请爬上去']:
   r=omni.finish(bad,bytes(12000),7,2)
   self.assertEqual(r['audio_pcm'],b'')
   self.assertEqual(r['reason'],'local_boundary_filter')
 def test_advice(self):
  r=omni.finish('室内窗框右侧还没拍全。',bytes(12000),7,2)
  self.assertTrue(len(r['audio_pcm'])>0)
  self.assertEqual(r['action'],'advice')
 def test_cancel(self):
  sp=speech68.Speech()
  self.assertFalse(sp.busy)
  sp.cancel()
  self.assertIsNone(sp.poll())
  sp.close()
  self.assertFalse(sp.begin_live())
 def test_expiry(self):
  sp=speech68.Speech();sp.preview(b'123')
  self.assertEqual(sp._picture(),b'123')
  sp._frame=(time.monotonic()-4,b'456')
  with self.assertRaises(InterruptedError):sp._picture()
 def test_resume(self):
  g=MagicMock(cloud=True,closed=False,cancel=threading.Event())
  old=g.cancel
  p63_guide.Guide.privacy_off(g)
  self.assertTrue(old.is_set())
  p63_guide.Guide.resume_cloud(g,3)
  self.assertFalse(g.cancel.is_set())
  self.assertTrue(g.cloud and old.is_set())
 def test_cue(self):
  g=MagicMock(cloud=True,ai68=dict(target='window',issue='cut',edge='right',confidence=.99),last_ai68=5)
  self.assertIn('右边',p63_guide.Guide.current_hint(g,7))
  self.assertFalse(p63_guide.Guide.current_hint(g,13))
 def test_snapshot(self):
  g=MagicMock();f=MagicMock()
  for live in (True,False):
   ui.top(g,f,f,list(range(9)),dict(det=False),45,30,True,'Wi-Fi',200,live,55,1,False,0,0,0,{})
   ui.home(g,f,f,list(range(9)),False,0,dict(low=True),{},True,False,True,None)
   ui.dock(g,f,f,list(range(9)),hud67.slots(640,480,(.2,)*5),live,True,False,False,False,False,'标记')
  self.assertGreater(f.call_count,12)
if __name__=='__main__':unittest.main()
