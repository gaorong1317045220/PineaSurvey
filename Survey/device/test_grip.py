"""Exercise press/hold/release through the real contact decoder and the field gesture map."""
import unittest,tempfile,json
from unittest.mock import MagicMock
from pathlib import Path
import panel69 as panel,handle69 as hw,survey_ui as ui
class Grip(unittest.TestCase):
 def setUp(self):
  tmp=tempfile.TemporaryDirectory();self.addCleanup(tmp.cleanup)
  f=Path(tmp.name)/'direction.json'
  f.write_text(json.dumps(dict(DOWN='UP',UP='DOWN',NEXT='PREV',PREV='NEXT')))
  self.c=panel.Controls(f);self.k=hw._Keys();self.t=0.
  self.d=dict(det=True,ready=True,stable=True,online=True,keys=[])
  self.drive('idle',0,48)
 def drive(self,mode,mask,n):
  out=[]
  for _ in range(n):
   self.t+=.01
   event=self.k.update(255^mask,self.t)
   self.d.update(keys=[name for j,name in enumerate(hw.NAMES) if self.k.stable&(1<<j)],ready=self.k.ready)
   action=self.c.route(mode,self.d,[event] if event else [],self.t)
   if action:
    out.append(action)
    if action in ('arm','resume_arm'):self.c.shown=True
  return out
 def hit(self,mode,key,long=False):
  raw=next((u for u,v in self.c.directions.items() if v==key),key)
  return self.drive(mode,1<<hw.NAMES.index(raw),118 if long else 16)+self.drive(mode,0,23)
 def test_single_hand(self):
  self.assertEqual(self.hit('idle','OK'),['help'])
  self.assertEqual(self.hit('idle','NEXT'),['room_next'])
  self.assertEqual(self.hit('idle','MEAS',True),['arm'])
  self.assertEqual(self.hit('idle','OK'),['confirm'])
  for k,long,a in [('OK',0,'mark'),('OK',1,'mic'),('NEXT',0,'room_next'),('PREV',0,'room_prev'),('UP',0,'check'),('DOWN',0,'map'),('DOWN',1,'sweep'),('MEAS',0,'stop')]:
   self.assertEqual(self.hit('rec',k,long),[a])
  self.assertEqual(self.hit('review','NEXT'),['page'])
  self.assertEqual(self.hit('review','UP',True),['resume_arm'])
  self.assertEqual(self.hit('review','OK'),['resume_confirm'])
  self.assertEqual(self.hit('rec','MEAS'),['stop'])
  self.assertEqual(self.hit('review','OK'),['save'])
  self.assertEqual(self.hit('saved','NEXT'),['switch'])
  self.assertEqual(self.hit('saved','OK'),['back'])
 def test_reentry(self):
  for k,l,a in [('UP',0,'time'),('DOWN',0,'unlit'),('PREV',1,'learn'),('DOWN',1,'exit'),('OK',1,'mic'),('UP',1,'ai')]:
   self.assertEqual(self.hit('idle',k,l),[a])
 def test_resume_requires_display_and_release(self):
  for data in [dict(ready=False),dict(online=False),dict(det=False)]:
   self.hit('review','UP',True)
   self.c.route('review',dict(self.d,**data),[],self.t)
   self.assertNotIn('resume_confirm',self.hit('review','OK'))
  self.hit('review','UP',True);self.c.shown=False
  self.assertEqual(self.hit('review','OK'),['cancel'])
  self.hit('review','UP',True)
  self.assertNotIn('confirm',self.hit('idle','OK'))
  self.hit('review','UP',True);self.drive('review',0,503)
  self.assertNotIn('resume_confirm',self.hit('review','OK'))
 def test_mode_transitions(self):
  self.hit('idle','MEAS',True)
  self.assertEqual(self.hit('idle','DOWN'),['cancel'])
  self.hit('review','UP',True)
  self.assertEqual(self.hit('review','MEAS'),['cancel'])
  self.hit('review','UP',True)
  self.assertEqual(self.hit('rec','MEAS'),['stop'])
 def test_quick_zones(self):
  g=MagicMock(start=0,next_due=50)
  i=0
  for step,expect in [(1,'房间一'),(1,'房间二'),(1,'走廊'),(-1,'房间二')]:
   i=ui.step_zone(i,step,g,99,600,9)
   self.assertEqual(ui.room(i),expect)
   g.log.assert_called_with(9,'zone_mark',label=expect,seq=99,ts_ns=600)
  self.assertEqual(set(ui.ZONE_ORDER),set(range(len(ui.ZONES))))
 def test_ui(self):
  for ai in (0,1):
   for live in (0,1):
    g=MagicMock()
    ui.help_card(g,g.rect,g.label,range(9),live,ai)
    self.assertEqual(g.label.call_count,12)
 def test_input_rejects_chords(self):
  self.assertFalse(self.drive('idle',3,155))
  self.assertFalse(self.c.until)
 def test_diag(self):
  for k,v in [('OK','commit'),('UP','reset'),('MEAS','back')]:
   self.assertEqual(self.c.diagnostic(self.d,[(k,'long')]),v)
   self.assertEqual(self.c.diagnostic(self.d,[(k,'short')]),'')

