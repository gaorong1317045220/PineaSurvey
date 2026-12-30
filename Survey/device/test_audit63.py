"""Synthetic-only tests, no camera, credentials or external network access."""
import json
import tempfile
import unittest
from pathlib import Path
import audit63 as audit


class Audit(unittest.TestCase):
    def setUp(self):
        tmp=tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.d=Path(tmp.name)

    def make(self,jump=False,bad_jpeg=False):
        tables={k:[] for k in audit.NAMES}
        with (self.d/'session.pvio').open('wb') as fp:
            def packet(kind,t,b):
                fp.write(audit.HEADER.pack(b'PVIO',kind,t,len(b))+b)
            packet(3,0,b'{}')
            for i in range(301):
                ts=i*audit.S//30
                seq=i+int(jump and i>=120)
                tables['cam0'].append((ts,seq,640,480,10000,128,0))
                packet(5,ts,audit.IMAGE.pack(640,480,seq,10000,128)+b'\xff\xd8xx'+(b'xx' if i==5 and bad_jpeg else b'\xff\xd9'))
            for i in range(101):
                ts=i*100_000_000
                tables['imu0'].append((ts,i,0,0,0,0,0,0))
                packet(1,ts,audit.IMU.pack(ts,i,0,0,0,0,0,0))
            for i,(ts,flag) in enumerate([(0,0),(0,0),(50_000_000,2),(10*audit.S,1)]):
                values=(ts,i,2100,2,flag,7)
                tables['laser0'].append(values)
                packet(4,ts,audit.L1.pack(ts,values[2],values[1],*values[3:]))
        for name,rows in tables.items():
            (self.d/(name+'.csv')).write_text('#test\n'+''.join(','.join(map(str,row))+'\n' for row in rows))

    def test_complete(self):
        self.make()
        (self.d/'coverage_p63.jsonl').write_text(json.dumps(dict(event='map_attempt',ts_ns=audit.S,seq=30))+'\n')
        (self.d/'coverage_p63.json').write_text(json.dumps(dict(requested=1)))
        (self.d/'vio_board_traj.txt').write_text('# header\n1 0 1 0 0 0 0 1\n')
        r=audit.inspect(self.d)
        self.assertEqual((r['issues'],r['warnings'],r['map_verified'],r['poses']),([],[],[30],1))
        self.assertTrue(r['stable_30fps'])
        self.assertEqual(r['streams']['cam0']['fps_by_second'],[30]*10)
        l=r['streams']['laser0']
        self.assertEqual((l['n'],l['manual_shots'],l['duplicate_ts_mm'],l['over_500ms']),(4,1,1,1))
        self.assertEqual(r['three_stream_overlap_s'],10)

    def test_missing_logs_corrupt_media(self):
        self.make(jump=True,bad_jpeg=True)
        r=audit.inspect(self.d)
        self.assertTrue(r['warnings'])
        self.assertEqual(r['streams']['cam0']['missing_seq'],1)
        self.assertEqual(r['jpeg_header_fail'],1)
        self.assertFalse(r['stable_30fps'])
        (self.d/'session.pvio').write_bytes(b'PV')
        self.assertTrue(audit.inspect(self.d)['issues'])

    def test_bad_identity_and_partial_log(self):
        self.make()
        f=self.d/'cam0.csv'
        f.write_text(f.read_text().replace('0,0,640,','0,4,640,',1))
        (self.d/'coverage_p63.jsonl').write_text('{"event":"map_attempt"}\n{"partial"')
        r=audit.inspect(self.d)
        self.assertFalse(r['streams']['cam0']['pvio_csv_match'])
        self.assertTrue(r['warnings'])
        self.assertFalse(r['stable_30fps'])

    def test_boundaries(self):
        s,bins=audit.stats([0,50_000_000,117_000_000,217_000_000,317_000_001])
        self.assertEqual((s['over_50ms'],s['over_67ms'],s['over_100ms']),(3,2,1))
        self.assertEqual(bins,[])


if __name__=='__main__':
    unittest.main()
