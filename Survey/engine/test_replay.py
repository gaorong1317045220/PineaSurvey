"""Offline regression fixtures. No board, service or user media needed."""
import json,tempfile,unittest
from pathlib import Path
import fieldlog,replay,opening_review
class Trace(unittest.TestCase):
 def setUp(self):
  root=tempfile.TemporaryDirectory();self.addCleanup(root.cleanup)
  self.dir=Path(root.name);self.src=self.dir/'take';self.src.mkdir()
  self.out=self.dir/'s00000';(self.out/'input/images').mkdir(parents=True)
  (self.dir/'input.json').write_text(json.dumps({'sources':{'s00000':str(self.src)}}))
  (self.src/'cam0.csv').write_text('#v,seq\n'+'\n'.join('%d,%d'%(1000000000+i*50000000,813+i)for i in range(120)))
  (self.src/'laser0.csv').write_text('#t,s,r,x,flag\n2000000000,3,6013,0,1\n2500000000,4,6158,0,1\n')
 def feed(self,*rows):
  (self.src/'coverage_p63.jsonl').write_text('\n'.join(json.dumps(x)for x in rows),'utf8')
  return replay.make_take(self.src,self.out,{}, {})
 def test_origin_and_clock(self):
  a=self.feed(dict(event='map_attempt',seq=823,t=.51),dict(event='map_response',seq=823,t=2,decision='glass',fresh=True),
    dict(event='cue',cue='glass',source='面壁',t=2.3),dict(event='voice_end',t=3.1,rc=0),
    dict(event='cue',cue='glass',source='复查',t=3.2),dict(event='voice_error',t=3.3))
  h,j=a['hints']
  self.assertEqual([h['review'],h['frame']['f'],h['now']['f'],a['reviews'][0]['said']],[0,10,46,0])
  self.assertTrue(h['status']=='播放完成' and j['status']!='播放完成')
  self.assertEqual(j['group'],'local');self.assertNotIn('review',j)
 def test_mismatch_never_binds(self):
  for d in [dict(fresh=False,decision='glass'),dict(fresh=True,decision='blur')]:
   a=self.feed(dict(event='map_response',seq=840,t=2,**d),dict(event='cue',cue='glass',source='面壁',t=2.06))
   self.assertNotIn('review',a['hints'][0])
 def test_older_and_newer_consults(self):
  q=[dict(event='omni_reply',t=4,seq=821,reason='TimeoutError'),
    dict(event='consult_start',t=.8,seq=829,input='grip',cloud=True),
    dict(event='omni_reply',seq=829,t=5,text='补拍上沿',model='MiniCPM-V-4.7-35B-A3B',check={'target':'window'},diagnostics={'fallback':'silent'})]
  a=self.feed(*q);self.assertEqual([x['state']for x in a['questions']],['error','ok'])
  self.assertEqual([x['t']for x in a['questions']],[.4,.8])
  self.assertEqual(a['questions'][1]['control'],'手柄')
  self.assertEqual([x['kind'] for x in fieldlog.marks(self.src,'s',q)],['语音状态','主动看图'])
 def test_failed_attempt(self):
  a=self.feed(dict(event='map_attempt',seq=840,t=1),dict(event='map_fail',seq=840,t=3,error='TimeoutError'),dict(event='map_attempt',seq=878,t=4))
  self.assertEqual([x['state']for x in a['reviews']],['error','pending'])
 def test_escaped_text_and_no_path(self):
  self.feed(dict(event='cue',t=.5,source='复查',text='</script><img src=bad>',cue='../other'))
  self.assertEqual(replay.build(self.dir)['local'],1)
  s=(self.dir/'guide.html').read_text('utf8')
  self.assertNotIn('</script><img src=bad>',s)
  self.assertNotIn(str(self.src),s)
 def test_no_trace(self):
  self.assertEqual(replay.build(self.dir),{})
 def test_empty_unknown_metadata(self):
  x=self.feed(dict(event='cue',cue='unknown',t=.5))
  self.assertEqual(x['hints'][0]['group'],'unknown')
 def test_partial_is_not_whole(self):
  self.assertEqual(replay.explain(dict(target='window',edge='top',issue='clear',complete='partial')),'窗框 · 上沿 · 局部可见')
 def test_clusters_never_mix(self):
  rows=[dict(wall=w,u=x,kind=k)for w,k,x in [('W1','window',0),('W1','door',0),('W1','window',.05),('W2','window',0),('W1','window',2.7)]]
  self.assertEqual(opening_review.clusters(rows),[[rows[0],rows[2]]])
 def test_bad_boxes(self):
  for x in [[0,0,3,1],[0,0,1024,400],[100,100,40,20],['0',0,500,400],None]:
   self.assertFalse(opening_review.box_ok(x))
  with self.assertRaises(ValueError):
   opening_review.parse('{"kind":"prompt","risk":"clear","same":"yes"}')
if __name__=='__main__':unittest.main()
