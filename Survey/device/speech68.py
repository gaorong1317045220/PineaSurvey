"""Push-to-talk and optional Maix-Speech KWS. Input never controls hardware.

Only explicit begin/live gestures start capture. Offline commands use 3 s of
audio in RAM, online consultations up to 4 s. A quiet consultation requests one
visual check. The command-line --wav self-test never opens the microphone.
"""
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import threading
import time
import wave

MODEL = '/root/models/am_3332_192_int8.mud'
# Command labels are the matched vocabulary, not a free-form transcript.
WORDS = (
    ('start','开始测量','kai1 shi3 ce4 liang2'),
    ('door','标记这扇门','biao1 ji4 zhe4 shan4 men2'),
    ('window','标记这扇窗','biao1 ji4 zhe4 shan4 chuang1'),
    ('check','检查遗漏','jian3 cha2 yi2 lou4'),
    ('stop','停止保存','ting2 zhi3 bao3 cun2'),
    ('outline','查看轮廓','cha2 kan4 lun2 kuo4'),
    ('start','开始量房','kai1 shi3 liang2 fang2'),
    ('door','标记房门','biao1 ji4 fang2 men2'),
    ('window','标记窗户','biao1 ji4 chuang1 hu4'),
    ('check','还有哪里','hai2 you3 na3 li3'),
    ('stop','停止录制','ting2 zhi3 lu4 zhi4'),
    ('outline','查看户型','cha2 kan4 hu4 xing2'),
)
ACTIONS = {row[0] for row in WORDS}
# The supplied AM decodes 12 CTC time slots per 768 ms chunk. Its command
# score is a product over pinyin syllables, and the five-syllable commands
# may straddle the decoder history. Also score BOTH halves of each phrase.
PHRASES = tuple(w[2] for w in WORDS)
HALVES = tuple((' '.join(w.split()[:2]),' '.join(w.split()[2:])) for w in PHRASES)
LEXICON = tuple(dict.fromkeys(PHRASES+tuple(x for pair in HALVES for x in pair)))
BLOCK = 24576   # 16 kHz, mono int16, 768 ms
BLANK = 1249    # CTC blank of am_3332_192_int8
TIMEOUT = 9.
def result(action, message, text='', **kw):
    return dict(action=action,text=text,message=message,**kw)

def decide(scores):
    fallback=result('unknown','未听清，请再点一次说话')
    if len(scores)!=len(WORDS) or not all(math.isfinite(s) and 0<=s<=1.0001 for s in scores):
        return fallback
    best=max(range(len(scores)),key=scores.__getitem__)
    code,label,_=WORDS[best]
    first=scores[best]
    next_score=max(s for s,w in zip(scores,WORDS) if w[0]!=code)
    # Conflicting or mixed commands fail closed. start and stop are proposals;
    # they must still pass the app's separate on-screen confirmation.
    if first < (.56 if code in ('start','stop') else .40) or first-next_score<.16 or next_score>.45:
        return fallback
    return result(code,label,label,score=round(first,3))

def normalized_scores(peaks,syllables):
    """Length-adjusted keyword evidence for one pass; not a probability."""
    out=[]
    for phrase,(head,tail) in zip(PHRASES,HALVES):
        size=len(phrase.split())
        # Reject extra words, e.g. negation before start or stop.
        if syllables != size:
            out.append(0.)
            continue
        first,last=peaks[head],peaks[tail]
        product=max(peaks[phrase],first*last if min(first,last)>=.04 else 0.)
        out.append(product**(1/size) if product>=.025 else 0.)
    return out

def wav_pcm(path):
    with wave.open(str(path),'rb') as f:
        if (f.getframerate(),f.getsampwidth(),f.getnchannels(),f.getcomptype())!=(16000,2,1,'NONE'):
            raise ValueError('16k mono s16le WAV required')
        n=f.getnframes()
        if not 3200<=n<=64000:
            raise ValueError('0.2 to 4 s WAV required')
        pcm=f.readframes(n)
        if len(pcm)!=n*2:raise ValueError('short wav')
        return pcm

def _decoder(pcm):
    # This runs strictly in the child. No microphone/system service/HTTP port.
    import array
    x=array.array('h',pcm)
    if not x or max(abs(i) for i in x)<75:
        return result('unknown','声音太小，请靠近后再说')
    # Include silence before and after a short utterance to flush the decoder.
    fd=os.memfd_create('p68-command',os.MFD_CLOEXEC)
    try:
        with os.fdopen(fd,'w+b',closefd=False) as f:
            # Same utterance at two offsets within the 64 ms CTC stride.
            # Pad to whole blocks so that tail syllables are flushed even
            # if the user talks up to the end of the recording.
            repeats=[]
            for lead in (32000,33152):
                blocks=math.ceil((lead+len(pcm)+32000)/BLOCK)
                f.write((b'\0'*lead+pcm).ljust(blocks*BLOCK,b'\0'))
                repeats.append(blocks)
            f.seek(0)
            from maix import nn,err
            speech=nn.Speech(MODEL)
            scores=[0.]*len(WORDS)
            def heard(row,n):
                for key,score in zip(LEXICON,row[:n]):
                    peaks[key]=max(peaks[key],float(score))
            def tokens(row,n):
                sequence.extend(i for i,_ in row[:n])
            try:
                rc=speech.init(nn.SpeechDevice.DEVICE_PCM,'/proc/self/fd/'+str(fd))
                if rc!=err.Err.ERR_NONE:raise RuntimeError('init')
                if speech.frame_time()!=768:raise RuntimeError('incompatible AM')
                rc=speech.raw(tokens)
                if rc!=err.Err.ERR_NONE:raise RuntimeError('raw')
                rc=speech.kws(list(LEXICON),[.001]*len(LEXICON),heard,True)
                if rc!=err.Err.ERR_NONE:raise RuntimeError('kws')
                runs=0
                for blocks in repeats:
                    peaks=dict.fromkeys(LEXICON,0.)
                    sequence=[]
                    for _ in range(blocks):
                        if speech.run(1)<=0:raise RuntimeError('short decode')
                        runs+=1
                    count=sum(token!=BLANK and (i==0 or token!=sequence[i-1])
                              for i,token in enumerate(sequence))
                    vote=normalized_scores(peaks,count)
                    scores=list(map(max,scores,vote))
                out=decide(scores)
                out.update(frames=runs,peaks=[round(v,3) for v in scores])
                return out
            finally:
                # Firmware bindings differ from their stubs. Child teardown
                # also frees Maix-Speech when explicit deinit is unavailable.
                close=getattr(speech,'deinit',None)
                if close:close()
    finally:os.close(fd)

def _child():
    os.nice(4)
    data=sys.stdin.buffer.read(128001)
    if not 6400<=len(data)<=128000 or len(data)%2:raise ValueError('PCM length')
    try:
        out=_decoder(data)
    except Exception as e:
        out=result('error','离线识别不可用，请用触屏',reason=type(e).__name__+': '+str(e)[:90])
    print('KWS68='+json.dumps(out,ensure_ascii=True,allow_nan=False),flush=True)

class Speech:
    def __init__(self):
        self._lock=threading.Lock()
        self._thread=None
        self._proc=None
        self._ticket=0
        self._closed=False
        self._reply=None
        self.busy=False
        self.status='点按说话'
        self._frame=None
        self._net=None
    def preview(self,jpg):
        self._frame=(time.monotonic(),jpg)
    def _picture(self):
        v=self._frame
        if not v or time.monotonic()-v[0]>1.8:raise InterruptedError()
        return v[1]
    def begin_live(self):
        with self._lock:
            if self._closed or self.busy or self._reply is not None or (self._thread and self._thread.is_alive()):
                return False
            self._ticket+=1
            self.busy=True
            self.status='准备听取提问'
            self._thread=threading.Thread(target=self._ask,args=(self._ticket,self._frame),daemon=True)
            self._thread.start()
            return True
    def _ask(self,ticket,at_press):
        import asyncio,omni,p63_map
        stats={}
        begin=time.monotonic()
        first=[at_press]
        def preview():
            if first:
                v=first.pop()
                if v and 0<=begin-v[0]<=1.8:return v[1]
            return self._picture()
        def status(s):
            if ticket==self._ticket:self.status=s
        def cancelled():return ticket!=self._ticket or self._closed
        async def run():
            with self._lock:
                if cancelled():return
                self._net=(asyncio.get_running_loop(),asyncio.current_task())
            return await asyncio.wait_for(omni.ask(p63_map.KEY.read_text().strip(),preview,status,cancelled,stats=stats),28)
        try:
            reply=asyncio.run(run())
            if cancelled():return
            pcm=reply.pop('audio_pcm')
            # Only local assets can play. Network fields never form a path.
            if reply.get('local_cue') in ('window','wall','corner','door','edge','glass','block','blur','ok','uncertain'):
                status(reply['message'])
                try:self._call(ticket,['/usr/bin/aplay','-q','-D','plughw:0,1',str(Path(__file__).resolve().parent/'voice'/(reply['local_cue']+'.wav'))],7)
                except Exception:reply['silent']=True
            elif pcm:
                status('面壁语音  ·  '+reply['message'][:20])
                try:self._call(ticket,['/usr/bin/aplay','-q','-D','plughw:0,1','-t','raw','-r','24000','-c','1','-f','S16_LE'],14,pcm)
                except Exception:reply['silent']=True
        except asyncio.CancelledError:return
        except Exception as exc:
            why=omni.fault(exc,stats.get('stage','connecting'))
            reply=result('error',omni.failure(why),source='MiniCPM-o-5.5',reason=why,
                         frames=stats.get('sent',0),diag=dict(stats,exception=type(exc).__name__),
                         duration=round(time.monotonic()-begin,2))
        finally:
            with self._lock:self._net=None
        with self._lock:
            if not cancelled():
                self._reply=reply
                self.busy=False
                self.status=reply['message']
    def begin(self):
        """Call only on a deliberate, debounced push-to-talk event."""
        return self._begin(None)
    def begin_wav(self,path):
        # No implicit mic fallback even if a test filename is invalid.
        if not path:return False
        return self._begin(str(path))
    def _begin(self,path):
        with self._lock:
            if self._closed or self.busy or self._reply is not None or (self._thread and self._thread.is_alive()):
                return False
            self._ticket+=1
            self.busy=True
            self.status='请说口令 · 3 秒' if path is None else '识别测试音频'
            self._thread=threading.Thread(target=self._work,args=(self._ticket,path),daemon=True)
            self._thread.start()
            return True
    def _call(self,ticket,args,timeout,data=None):
        with self._lock:
            if ticket!=self._ticket:raise InterruptedError()
            env=dict(os.environ,OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1',MKL_NUM_THREADS='1')
            # Avoid inheriting any stdout or listening handles from the scanner.
            p=subprocess.Popen(args,env=env,stdin=subprocess.PIPE if data is not None else subprocess.DEVNULL,
                               stdout=subprocess.PIPE,stderr=subprocess.DEVNULL,close_fds=True)
            self._proc=p
        try:
            out,_=p.communicate(data,timeout=timeout)
            if p.returncode:raise RuntimeError('process rc '+str(p.returncode))
            return out
        finally:
            if p.poll() is None:
                p.kill()
                p.communicate(timeout=1)
            with self._lock:
                if self._proc is p:self._proc=None
    def _work(self,ticket,path):
        mode='wav' if path is not None else 'mic'
        fault='麦克风不可用' if path is None else '音频样本格式错误'
        try:
            if path is not None:
                pcm=wav_pcm(path)
            else:
                pcm=self._call(ticket,['/usr/bin/arecord','-q','-D','plughw:0,0','-t','raw',
                                '-r','16000','-c','1','-f','S16_LE','-d','3'],4.5)
                if len(pcm)!=96000:raise ValueError('short recording')
            with self._lock:
                if ticket!=self._ticket:return
                self.status='本机识别中'
            fault='识别失败，请使用触屏'
            data=self._call(ticket,['/usr/bin/python3','-B',os.path.abspath(__file__),'--decode-pcm'],TIMEOUT,pcm)
            pcm=None
            line=data.rsplit(b'KWS68=',1)[-1].splitlines()[0]
            out=json.loads(line)
            if out['action'] not in ACTIONS|{'unknown','error'}:raise ValueError('decoder response')
        except subprocess.TimeoutExpired:
            out=result('error','语音超时，请使用触屏')
        except Exception as e:
            out=result('error',fault,reason=type(e).__name__+': '+str(e)[:75])
        with self._lock:
            if ticket==self._ticket:
                out['source']=mode
                self._reply=out
                self.busy=False
                self.status=out['message']
    def poll(self):
        with self._lock:
            out=self._reply
            self._reply=None
            return out
    def cancel(self):
        with self._lock:
            self._ticket+=1
            if self._net:
                try:self._net[0].call_soon_threadsafe(self._net[1].cancel)
                except RuntimeError:pass
            self._reply=None
            self.busy=False
            self.status='点按说话'
            if self._proc is not None and self._proc.poll() is None:
                try:self._proc.kill()
                except OSError:pass
    def close(self):
        with self._lock:self._closed=True
        self.cancel()
        if self._thread:self._thread.join(timeout=.35)

def check_wav(path):
    s=Speech()
    try:
        if not s.begin_wav(path):return result('error','音频路径无效')
        until=time.monotonic()+TIMEOUT+2
        while time.monotonic()<until:
            answer=s.poll()
            if answer is not None:return answer
            time.sleep(.035)
        return result('error','回放超时')
    finally:s.close()

if __name__=='__main__':
    if sys.argv[1:]==['--decode-pcm']:_child()
    elif len(sys.argv)==3 and sys.argv[1]=='--wav':
        answer=check_wav(sys.argv[2]);print(json.dumps(answer,ensure_ascii=False))
        sys.exit(0 if answer['action'] in ACTIONS else 2)
    else:raise SystemExit('Usage: speech68.py --wav 16k-mono-s16le.wav')

