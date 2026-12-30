"""Gesture, isolation, display and direction learning with no board access."""
import json,itertools,tempfile,unittest
from pathlib import Path
from unittest.mock import MagicMock
import panel69 as p
import field67

class Controls(unittest.TestCase):
    def setUp(self):
        tmp=tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path=Path(tmp.name)/'keys.json'
        self.c=p.Controls(self.path)
        self.d=dict(online=True,ready=True,stable=True,det=True,low=True,
                    keys=[],error='',fault='',raw=255,volts=3.81,soc=48)
    def press(self,k,t=11.,kind='short',mode='idle',**new):
        return self.c.route(mode,dict(self.d,**new),[(k,kind)],t)
    def arm(self):
        self.assertEqual(self.press('MEAS',10,'long',keys=['MEAS']),'arm')
        self.c.shown=True
        self.c.route('idle',self.d,[],10.2)
    def test_single_gesture(self):
        for key in p.PINS:
            for mode in ('review','saved','idle','rec'):
                for kind in ('short','long'):
                    self.c.cancel()
                    self.assertNotEqual(self.press(key,kind=kind,mode=mode),'confirm')
    def test_confirm_only_once(self):
        self.arm()
        self.assertEqual(self.press('OK'),'confirm')
        self.assertEqual(self.press('OK'),'help')
    def test_held_measure_ignored(self):
        self.press('MEAS',10,'long')
        self.c.shown=True
        self.c.route('idle',dict(self.d,keys=['MEAS']),[],10.8)
        self.assertEqual(self.press('OK'),'cancel')
    def test_too_fast_stale_missing_display(self):
        for t in (10.11,10.44,15,19):
            self.arm()
            self.assertNotEqual(self.press('OK',t),'confirm')
        self.arm()
        self.c.shown=False
        self.assertEqual(self.press('OK'),'cancel')
    def test_cancellation(self):
        for damage in (dict(det=False),dict(online=False),dict(fault='error'),dict(ready=False),dict(stable=False)):
            self.arm()
            self.c.route('idle',dict(self.d,**damage),[],10.3)
            self.assertNotEqual(self.press('OK'),'confirm')
        self.arm()
        self.c.route('idle',self.d,[],10.3,touch=True)
        self.assertNotEqual(self.press('OK'),'confirm')
        self.arm()
        self.assertFalse(self.c.route('idle',self.d,[('MEAS','long'),('OK','short')],11))
        self.assertNotEqual(self.press('OK',11.2),'confirm')
    def test_stop_wins(self):
        for kind in ('short','long'):
            self.assertEqual(self.c.route('rec',self.d,[('MEAS',kind)],11,True),'stop')
        self.assertEqual(self.press('OK',mode='rec'),'mark')
        self.assertEqual(self.press('OK',mode='review'),'save')
        self.assertEqual(self.press('OK',mode='saved'),'back')
    def test_incomplete_calibration(self):
        self.c.teach(self.d,[('OK','short')])
        self.assertFalse(self.c.learn)
        self.c.teach(self.d,[('MEAS','long')])
        self.assertFalse(self.c.learn)
        for key in ('MEAS','OK','DOWN','DOWN','NEXT','UP'):
            self.c.teach(self.d,[(key,'short')])
        self.assertFalse(self.c.commit(self.d))
        self.assertFalse(self.path.exists())
        self.c.teach(dict(self.d,stable=False),[])
        self.assertFalse(self.c.learn)
    def test_round_trip(self):
        for physical in itertools.permutations(p.ORDER[2:]):
            self.c.reset()
            for key in ('MEAS','OK')+physical:
                self.c.teach(self.d,[(key,'short')])
            self.assertTrue(self.c.commit(self.d))
            self.c=p.Controls(self.path)
            self.assertEqual([self.press(k,mode='rec') for k in physical],['check','map','room_prev','room_next'])
            self.assertEqual(self.press('MEAS',mode='rec'),'stop')
    def test_broken_file_never_changes_meas_or_center(self):
        for payload in (b'{',b'[]',b'{"MEAS":"NEXT"}',b'{"NEXT":"OK","PREV":"UP","UP":"NEXT","DOWN":"DOWN"}'):
            self.path.write_bytes(payload)
            self.c=p.Controls(self.path)
            self.assertEqual(self.press('UP'),'learn')
            self.assertEqual(self.press('OK',kind='long'),'mic')
            self.assertEqual(self.press('MEAS'),'hint')
    def test_status(self):
        self.assertEqual(p.pct(-1),'--')
        self.assertEqual(p.pct(None),'--')
        self.assertEqual(p.pct(0),'0%')
        self.assertEqual(p.pct(100),'100%')
        self.assertFalse(field67.acknowledged({'iHALT':True,'iLD:0':True,'L_ON_low':False}))
    def test_layout(self):
        for data in (self.d,dict(det=False,ready=False),dict(self.d,low=False,alert=True)):
            texts=[]
            def check(hud,box,*args,**kwargs):
                x,y,w,h=box if isinstance(box,tuple) else (box,*args[:3])
                self.assertTrue(0<=x<x+w<=640 and 0<=y<y+h<=480)
                texts.append(args[0])
            p.draw(MagicMock(),check,check,range(9),data,91,self.c)
            p.power(MagicMock(),640,check,range(9),data,91)
            self.assertIn('机身 91%',texts)
            self.assertIn('手柄 48%' if data.get('det') else '手柄 --',texts)

