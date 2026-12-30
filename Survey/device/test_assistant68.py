"""Regression tests for intent, privacy, cross-view constraints and recording output."""
import json, tempfile, threading
from types import SimpleNamespace
from pathlib import Path
from test_guide63 import Offline,guide,api,DOOR,IMAGE
import assistant68 as ai

class Policy(Offline):
    def test_room(self):
        v=ai.RoomLedger()
        d=dict(room='office',room_confidence=.94)
        self.assertEqual(v.add(1,d,0,0),'待辨认')
        self.assertEqual(v.add(1,d,1,0),'待辨认')
        self.assertEqual(v.add(2,d,2,0),'办公室')
        self.assertEqual(v.add(3,dict(d,room='corridor'),3,0),'办公室')
        self.assertEqual(v.add(4,dict(d,room='corridor'),4,0),'走廊')
        v.reset()
        self.assertEqual(v.add(5,dict(d,room_confidence=.15),6,1),'待辨认')
        self.assertEqual(len(v.history),5)
    def test_safety(self):
        self.assertEqual(ai.command('start',False),'prompt')
        self.assertEqual(ai.command('start',True),'already')
        self.assertEqual(ai.command('stop',True,False),'expired')
        self.assertEqual(ai.command('door',False),'idle')
        self.assertEqual(ai.command('laser',False),'unknown')
        self.assertEqual(ai.command('check',True),'check')
    def test_cloud(self):
        d=dict(DOOR,room='office',priority='door',complete='yes',room_confidence=.94,
               audio='never',command='run',laser=True)
        a=api.parse(json.dumps(d))
        self.assertEqual(a['complete'],'unknown')
        self.assertEqual(a['room'],'office')
        self.assertFalse(set(a)&{'audio','command','laser'})
        self.assertEqual(ai.cue(a,None),'door')
        self.assertEqual(ai.cue(dict(a,issue='blur'),None),'blur')
        self.assertEqual(ai.cue(dict(a,issue='glare',target='glass'),None),'glass')
        self.assertEqual(ai.extras(dict(room_confidence=True,room='weird',priority='start')),{})
    def test_minimal_data(self):
        conn=self.connect.return_value
        r=conn.getresponse.return_value
        r.status=200
        r.read.return_value=json.dumps({'choices':[{'message':{'content':json.dumps(DOOR)}}]}).encode()
        api.ask(IMAGE,dict(focus='door',audio='wav-secret',transcript='private',gap=False,unseen=True,coordinate='secret'),threading.Event())
        content=json.loads(conn.request.call_args.args[2])['messages'][0]['content']
        self.assertEqual(len(content),2)
        self.assertIn(ai.FOCUS['door'],content[1]['text'])
        self.assertNotIn('secret',str(content))
        self.assertNotIn('private',str(content))
        self.assertEqual(conn.request.call_count,1)
    def test_focus(self):
        g=SimpleNamespace(cloud=True,busy=False,requested=8,limit=8,last_req=2,next_due=8,yaw=-3.12,mode='VIO')
        self.assertFalse(ai.focus(g,'door',2.2))
        g.requested=7
        self.assertTrue(ai.focus(g,'door',2.2))
        self.assertEqual(g.next_due,5)
        self.assertTrue(ai.same_view(('VIO',3.1),g))
        self.assertFalse(ai.same_view(('IMU',3.1),g))
        self.assertFalse(ai.same_view(('VIO',1.6),g))
        g.cloud=False
        self.assertFalse(ai.focus(g,'check',7))
    def test_save(self):
        with tempfile.TemporaryDirectory() as tmp:
            g=guide.Guide(tmp,False,False,None,start=0.)
            g.offer(4.)
            g.stop()
            info=json.loads((Path(tmp)/'outline68.json').read_bytes())
            self.assertIn('at_stop',info)
            self.assertEqual(info['score'],0)
            self.assertFalse(info['geometry']['lines'])
            info=json.loads((Path(tmp)/'assistant68.json').read_bytes())
            self.assertFalse(info['summary']['requested'])
            self.assertNotIn('audio',info)
            self.assertFalse(self.connect.called)

