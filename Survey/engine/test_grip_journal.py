"""Synthetic input against the exact collector/PC file schema. No board access."""
import unittest,tempfile
from pathlib import Path
import fieldlog as log

class Journal(unittest.TestCase):
 def test_no_range_preserves_frame(self):
  with tempfile.TemporaryDirectory()as td:
   d=Path(td)
   (d/'cam0.csv').write_text('# t,num\n0,301\n33333333,302\n66666666,303\n')
   (d/'laser0.csv').write_text('#t,s,r,x,flag\n66666666,4,3330,0,2\n')
   events=[dict(event='handle_action',action='mark',seq=i)for i in (301,303)]
   r=log.marks(d,'cam',events)
   self.assertEqual([(v['seq'],v['kind'])for v in r],[(301,'留点'),(303,'手动斜距')])
   self.assertNotIn('3.330',r[0]['text'])
   self.assertIn('3.330',r[1]['text'])
 def test_real_clock(self):
  with tempfile.TemporaryDirectory()as td:
   d=Path(td)
   (d/'cam0.csv').write_text('# t,num\n'+'\n'.join(str(2000000000+i*33333333)+','+str(881+i)for i in range(90)))
   (d/'laser0.csv').write_text('#t,s,r,x,flag\n2000000000,3,6013,0,1\n3500000000,4,3456,0,2\n')
   r=log.marks(d,'cam',[
    dict(event='zone_mark',label='房间二',seq=920),dict(event='zone_mark',label='房间一',seq=881),
    dict(event='handle_action',action='check',seq=903),dict(event='handle_action',action='sweep',seq=927),
    dict(event='handle_action',action='mark',seq=928),dict(event='field_mark',seq=928),
    dict(event='omni_reply',text='右窗框',seq=909,t=2.35)])
   self.assertEqual([i['f']for i in r],[0,22,28,39,45,46,47])
   self.assertEqual([i['kind']for i in r],['分区','检查遗漏','语音手记','分区','手动斜距','扫测请求','留点'])
   self.assertEqual([i['label']for i in r],['房间一']*3+['房间二']*4)
   self.assertIn('3.456',r[4]['text'])
   self.assertNotIn('3.456',r[5]['text'])
if __name__=='__main__':unittest.main()
