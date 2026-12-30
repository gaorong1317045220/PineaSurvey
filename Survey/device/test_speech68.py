"""Offline speech policy regression tests. No device, microphone or network."""
import json
import tempfile
import time
import unittest
import wave
import threading
from unittest.mock import patch
from pathlib import Path
import speech68 as sp


class SpeechTests(unittest.TestCase):
    def scores(self, *vals):
        return list(vals)+[0.]*(len(sp.WORDS)-len(vals))

    def test_one_keyword_per_action(self):
        self.assertEqual(sp.ACTIONS,{'start','stop','door','window','outline','check'})
        for i,(action,label,_) in enumerate(sp.WORDS):
            row=self.scores()
            row[i]=.88
            out=sp.decide(row)
            self.assertEqual((out['action'],out['text']),(action,label))
    def test_bad_scores(self):
        for score in [[],self.scores(),self.scores(.8,float('nan')),self.scores(4),
                      self.scores(.39),self.scores(.91,.74),self.scores(.52),
                      self.scores(0,.42,.40), self.scores(0,0,0,0,.49)]:
            self.assertEqual(sp.decide(score)['action'],'unknown')
    def test_duplicates(self):
        scores=self.scores(.86)
        scores[6]=.81
        self.assertEqual(sp.decide(scores)['action'],'start')
    def test_multiblock_speech_requires_both_halves(self):
        for i in (1,2):
            peaks=dict.fromkeys(sp.LEXICON,0.)
            head,tail=sp.HALVES[i]
            peaks[head]=.90
            self.assertEqual(sp.decide(sp.normalized_scores(peaks,5))['action'],'unknown')
            peaks[tail]=.15
            self.assertEqual(sp.decide(sp.normalized_scores(peaks,5))['action'],sp.WORDS[i][0])
    def test_extra_syllables_refuse_action(self):
        peaks=dict.fromkeys(sp.LEXICON,0.)
        peaks[sp.PHRASES[0]]=.95
        self.assertEqual(sp.decide(sp.normalized_scores(peaks,4))['action'],'start')
        for count in (0,1,2,3,5,6,7):
            self.assertEqual(sp.decide(sp.normalized_scores(peaks,count))['action'],'unknown')
    @staticmethod
    def reply():
        return b'library log\nKWS68='+json.dumps(sp.decide([0.,0.,0.,.91]+[0.]*(len(sp.WORDS)-4))).encode('utf8')+b'\n'
    def test_explicit_mic_once(self):
        s=sp.Speech()
        with patch.object(s,'_call',side_effect=[bytes(96000),self.reply()]) as call:
            self.assertIsNone(s.poll())
            self.assertEqual(call.call_count,0)
            self.assertTrue(s.begin())
            self.assertFalse(s.begin())
            s._thread.join(timeout=1)
            self.assertFalse(s.begin())  # pending reply
            self.assertEqual(call.call_count,2)
            self.assertEqual(call.call_args_list[0].args[1][0],'/usr/bin/arecord')
            self.assertEqual(call.call_args_list[0].args[1][-2:],['-d','3'])
            answer=s.poll()
            self.assertEqual(answer['source'],'mic')
            self.assertEqual(answer['action'],'check')
            self.assertIsNone(s.poll())
            self.assertFalse(s.busy)
            s.close()
            self.assertFalse(s.begin())
    def test_wav_without_mic(self):
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'speech.wav'
            with wave.open(str(path),'wb') as f:
                f.setparams((1,2,16000,0,'NONE','not compressed'))
                f.writeframes(bytes(25000))
            with patch.object(sp.Speech,'_call',return_value=self.reply()) as call:
                answer=sp.check_wav(path)
                self.assertEqual(call.call_count,1)
                self.assertEqual(call.call_args.args[1][0],'/usr/bin/python3')
                self.assertEqual(call.call_args.args[1][-1],'--decode-pcm')
                self.assertEqual(answer['source'],'wav')
                self.assertEqual(answer['action'],'check')
    def test_bad_wav_never_opens_mic(self):
        with patch.object(sp.Speech,'_call') as call:
            for path in ['',None,'/missing/speech.wav']:
                self.assertEqual(sp.check_wav(path)['action'],'error')
            self.assertEqual(call.call_count,0)
    def test_cancel_never_delivers_stale_action(self):
        wait=threading.Event()
        def fake(*args):
            wait.wait(.3)
            return bytes(96000)
        s=sp.Speech()
        with patch.object(s,'_call',side_effect=fake):
            s.begin()
            s.cancel()
            wait.set()
            s._thread.join(1)
            self.assertIsNone(s.poll())
            self.assertFalse(s.busy)
    def test_timeout_does_not_retry(self):
        s=sp.Speech()
        with patch.object(s,'_call',side_effect=sp.subprocess.TimeoutExpired('record',4.5)) as call:
            s.begin();s._thread.join(1)
            self.assertEqual(s.poll()['action'],'error')
            self.assertEqual(call.call_count,1)
    def test_silence(self):
        self.assertEqual(sp._decoder(bytes(96000))['action'],'unknown')

if __name__=='__main__':unittest.main()

