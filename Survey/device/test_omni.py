"""Exercise the consultation state machine without opening sound, camera, cloud or serial devices."""
import asyncio, unittest
from unittest.mock import patch
import numpy as np
import omni,p63_map,p63_guide

PIC=b'\xff\xd8frame'
def sample():
 return dict(confidence=.91,target='window',edge='right',issue='cut')
class TestQuestion(unittest.TestCase):
 def test_dc(self):
  self.assertEqual(omni.level(bytes(3200)),-96)
  self.assertLess(omni.level(b'\x20\x30'*1600),-80)
  self.assertFalse(omni.speech_detected([-58]*24))
  self.assertFalse(omni.speech_detected([-60]*21+[-22]+[-61]*12))
 def test_levels(self):
  self.assertTrue(omni.speech_detected([-73,-70,-70,-48,-51,-31,-50,-20]))
  self.assertFalse(omni.speech_detected([-40,-42,-40,-41,-42,-41]))
  x=omni.normalise(np.tile(np.array([270,-270],dtype='<i2'),8000).tobytes())
  self.assertEqual(len(x),64000)
  self.assertGreater(np.frombuffer(x,dtype='<f4').max(),.05)
 def test_cue_labels(self):
  for origin,head in [('面壁','面壁巡检'),('本地','本地引导'),('补扫','本地补扫'),('定位','本地定位'),('墙段','本地墙段')]:
   g=type('Guide',(),dict(origin=origin,text='换角度'))()
   self.assertTrue(p63_guide.Guide.playing_hint(g).startswith(head))
 def test_visual(self):
  r=omni.visual_result(sample(),'silent')
  self.assertIn('右边',r['message'])
  self.assertEqual(r['source'],p63_map.MODEL)
  self.assertEqual(r['local_cue'],'window')
  self.assertEqual(r['action'],'advice')
  d=dict(sample(),issue='unknown')
  self.assertEqual(omni.visual_result(d,'silent')['local_cue'],'uncertain')
  self.assertEqual(omni.visual_result(dict(sample(),confidence=.32),'silent')['local_cue'],'uncertain')
  self.assertEqual(omni.visual_result(dict(sample(),issue='glare'),'silent')['local_cue'],'glass')
  self.assertEqual(omni.visual_result(dict(error='http_401'),'silent')['reason'],'auth')
 def test_status(self):
  self.assertEqual(omni.fault(asyncio.TimeoutError(),'listening'),'listening')
  self.assertEqual(omni.fault(asyncio.TimeoutError(),'connecting'),'connect_timeout')
  self.assertEqual(omni.fault(asyncio.TimeoutError(),'visual'),'visual_timeout')
  self.assertNotIn('听',omni.failure('visual_timeout'))
 def call(self,case='silent'):
  counts=[]
  async def feed(units,gate,status,cancelled,stats,sim):
   self.assertIsNotNone(sim)
   stats['voiced']=case!='silent'
   if case=='mic':stats['mic_failed']=True
   gate.set()
  async def dialog(secret,frame,status,cancelled,units,trace,stats,check):
   counts.append('speech')
   if case=='timeout':
    stats.update(created=True,stage='listening',sent=8,listens=8)
    raise asyncio.TimeoutError()
   if case=='cancel':raise asyncio.CancelledError()
   if case=='auth':
    e=RuntimeError();e.response=type('Status',(),dict(status_code=403))();raise e
   return omni.finish('门框请再补拍',bytes(4000),0,0)
  def vision(jpg,state,cancelled):
   self.assertTrue(state['manual']);self.assertEqual(jpg,PIC)
   counts.append('visual')
   return sample()
  with patch.object(omni,'record',feed),patch.object(omni,'dialogue',dialog),patch.object(p63_map,'ask',vision):
   reply=asyncio.run(omni.ask('not-a-key',lambda:PIC,lambda s:None,lambda:False,bytes(128000)))
  return reply,counts
 def test_silent(self):
  r,c=self.call()
  self.assertEqual(c,['visual'])
  self.assertEqual(r['diag']['fallback'],'silent')
  self.assertFalse(r['diag']['created'])
  self.assertEqual(r['frames'],1)
 def test_mic(self):
  r,c=self.call('mic')
  self.assertEqual(c,['visual']);self.assertEqual(r['diag']['fallback'],'mic_failed')
 def test_voiced(self):
  r,c=self.call('question');self.assertEqual(c,['speech'])
  self.assertEqual(r['diag']['stage'],'answered')
  self.assertEqual(r['text'],'门框请再补拍')
 def test_noanswer(self):
  r,c=self.call('timeout')
  self.assertEqual(c,['speech','visual']);self.assertEqual(r['diag']['fallback'],'listening')
  self.assertEqual(r['diag']['sent'],8);self.assertEqual(r['diag']['visual_checks'],1)
 def test_auth(self):
  r,c=self.call('auth')
  self.assertEqual(c,['speech']);self.assertEqual(r['reason'],'auth')
 def test_cancel(self):
  with self.assertRaises(asyncio.CancelledError):self.call('cancel')
  with patch.object(p63_map,'ask') as f:
   with self.assertRaises(InterruptedError):asyncio.run(omni.inspect(PIC,print,lambda:True,'silent',{}))
   f.assert_not_called()
if __name__=='__main__':unittest.main()

