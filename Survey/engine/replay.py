"""Offline, per-exposure guide trace. Never stores mic input or calls a service."""
from pathlib import Path
import base64,bisect,csv,json,math,os,re,sys
from collections import Counter
ROOT=Path(__file__).resolve().parent
VOICE=(ROOT/'voice') if getattr(sys,'frozen',False) else ROOT.parent/'device/voice'
TARGET={'wall':'墙面','door':'门框','window':'窗框','glass':'玻璃','corner':'墙角','other':'其他区域'}
RISK={'glare':'反光','blocked':'有遮挡','blur':'画面模糊','unknown':'待复核','partial':'局部可见','cut':'出框','clear':'清晰'}
SIDE={'left':'左边','right':'右边','top':'上沿','bottom':'下沿','multiple':'多侧','none':''}
LOCAL={'复查':'本机记住了面壁先前标记的位置，转回相近方向时再次提醒。','清单':'本机进入离场检查，提示查看补扫清单。','补扫':'本机按覆盖记录安排补扫。','墙段':'本机按已扫墙段判断缺口。','朝向':'本机按已拍过的方向提醒补扫。','本地':'本机根据当前定位或采集状态发出提示。'}
def pack(p,kind):
 return 'data:'+kind+';base64,'+base64.b64encode(p.read_bytes()).decode('ascii')
def read(p):
 return json.loads(p.read_bytes()) if p.is_file() else {}
def small(x):return ' '.join(str(x or '').split())[:190]
def number(v,default=0):
 try:
  val=float(v)
  if math.isfinite(val):return val
 except (ValueError,TypeError):pass
 return default
def explain(e):
 issue=e.get('issue')
 text=RISK.get(issue,'需复核')
 if e.get('complete')=='partial' and issue in ('clear',None):text='局部可见'
 return ' · '.join(x for x in [TARGET.get(e.get('target'),'现场'),SIDE.get(e.get('edge')),text] if x)
def make_take(src,part,photos,audio):
 log=src/'coverage_p63.jsonl'
 if not log.is_file() or not (src/'cam0.csv').is_file():return
 stamps=[];seqs=[];index={}
 with (src/'cam0.csv').open(encoding='utf-8-sig',newline='') as f:
  for row in csv.reader(f):
   if len(row)<2:continue
   try:ts,seq=int(row[0]),int(row[1])
   except ValueError:continue
   index[seq]=len(stamps);stamps.append(ts);seqs.append(seq)
 if not stamps:return
 status=read(src/'quality63.json').get('status',{})
 def locate(e,use_seq=True):
  if use_seq and e.get('seq') in index:return index[e['seq']]
  stamp=e.get('ts_ns') if use_seq else None
  target=number(stamp,stamps[0]+number(e.get('t'))*1e9)
  i=min(len(stamps)-1,bisect.bisect_left(stamps,target))
  return i-1 if i and abs(stamps[i-1]-target)<abs(stamps[i]-target) else i
 def photo(e,use_seq=True):
  i=locate(e,use_seq)
  key=part.name+'_'+str(i)
  file=part/'input/images'/('%06d.jpg'%i)
  if key not in photos and file.is_file():photos[key]=pack(file,'image/jpeg')
  return dict(key=key,t=round((stamps[i]-stamps[0])/1e9,3),f=i,seq=seqs[i])
 start={};hints=[];reviews=[];questions=[];pending={};consult={};last=None;playing=None;bad=0
 for raw in log.read_bytes().splitlines():
  if not raw.strip():continue
  try:e=json.loads(raw)
  except ValueError:bad+=1;continue
  if not isinstance(e,dict):bad+=1;continue
  kind=e.get('event');t=round(number(e.get('t')),3);seq=e.get('seq')
  if kind=='start':start=e
  elif kind=='map_attempt':
   entry=dict(t=t,frame=photo(e),title='未见返回记录',state='pending',model=small(start.get('model','面壁巡检')))
   pending[seq]=entry;reviews.append(entry)
  elif kind in ('map_response','map_fail','map_discarded'):
   entry=pending.pop(seq,None)
   if entry is None:
    entry=dict(frame=photo(e),model=small(start.get('model','面壁巡检')))
    entry['t']=entry['frame']['t'];reviews.append(entry)
   ok=kind=='map_response'
   entry.update(title=explain(e) if ok else '巡检未采用' if kind=='map_discarded' else '巡检未返回',
     state='ok' if ok else 'discarded' if kind=='map_discarded' else 'error',at=t,reason=small(e.get('error') or e.get('reason')),
     fresh=bool(e.get('fresh')),elapsed=number(e.get('latency_s'),max(0.,t-entry['t'])),decision=small(e.get('decision')))
   box=e.get('bbox')
   if isinstance(box,list) and len(box)==4 and all(type(x) in (int,float) and 0<=x<=1000 for x in box) and box[0]<box[2] and box[1]<box[3]:entry['box']=box
   last=entry if ok else None
  elif kind=='cue':
   name=small(e.get('cue'));source=small(e.get('source'))
   direct=source=='面壁'
   # A time-adjacent reply by itself is not evidence of a link.
   linked=direct and last and 'said' not in last and 0<=t-last['at']<5 and ((last['fresh'] and last['decision']==name) or name=='closed')
   moment=photo(e,False)
   item=dict(t=t,code=name,origin=source,group='map' if direct else ('local' if source else 'unknown'),
    title=small(e.get('text') or name),frame=last['frame'] if linked else moment,now=moment,
    status='未见播放回执',why=('面壁巡检返回后，本机选择对应提示音。' if linked else '日志标为面壁触发，无法可靠关联原图。') if direct else LOCAL.get(source,'按设备日志归类。'))
   if linked:
    last['said']=len(hints);item['review']=len(reviews)-1
   if status.get('hardware')=='RM01_V3_R2' and start.get('version')=='P6.9' and re.fullmatch('[a-z_]{1,25}',name):
    ref=VOICE/(name+'.wav')
    if ref.is_file() and name not in audio:audio[name]=pack(ref,'audio/wav')
    item['sample']=name if name in audio else ''
   hints.append(item);playing=item
  elif kind in ('voice_end','voice_error') and playing is not None:
   playing.update(status='播放完成' if kind=='voice_end' and e.get('rc')==0 else '播放中断或失败',end=t)
   playing=None
  elif kind=='consult_start':consult[seq]=e
  elif kind=='omni_reply':
   touch=consult.pop(seq,{})
   diag=e.get('diagnostics') or {};reason=small(e.get('reason'));text=small(e.get('text'))
   frame=photo(e);visual=bool(e.get('check')) or str(e.get('model','')).startswith('MiniCPM-V')
   label='面壁看图' if visual else '面壁语音'
   why='本次没有收到回答。' if not text else ('面壁返回画面建议。' if visual else '面壁返回了语音问答结果。')
   if reason=='TimeoutError':why='等待回答超时。旧日志未记录麦克风电平和握手状态，单凭超时不能判定断网。'
   if diag.get('fallback')=='silent':why='本机没有检测到明显语音，改为请面壁查看这一帧。'
   elif diag.get('fallback'):why='语音未完成，已尝试单帧复核。'
   questions.append(dict(t=number(touch.get('t'),frame['t']),at=t,frame=frame,model=small(e.get('model')),title=label+('已返回' if text else '未完成'),text=text,why=why,reason=reason,state='ok' if text else 'error',control={'grip':'手柄','screen':'触屏'}.get(touch.get('input'),'')))
 for e in consult.values():
  if e.get('cloud'):questions.append(dict(t=number(e.get('t')),title='未见问答回执',frame=photo(e),why='日志只记录了请求。',state='pending'))
 if not (hints or reviews or questions):return
 duration=round((stamps[-1]-stamps[0])/1e9,3)
 return dict(name=src.name,duration=duration,frames=len(stamps),fps=round((len(stamps)-1)/max(.001,duration),2),
   dropped=status.get('dropped'),hints=hints,reviews=reviews,questions=questions,bad=bad)
def build(job):
 m=read(job/'input.json');photos={};audio={};takes=[]
 for k,s in m.get('sources',{}).items():
  if not re.fullmatch(r's[0-9]{5}',k):continue
  take=make_take(Path(s),job/k,photos,audio)
  if take:takes.append(take)
 if not takes:return {}
 hints=[h for t in takes for h in t['hints']]
 counts=Counter(h['group'] for h in hints)
 summary=dict(total=len(hints),direct=counts['map'],local=counts['local'],reviews=sum(len(t['reviews'])for t in takes),questions=sum(len(t['questions']) for t in takes))
 template=(ROOT/'review_template.html').read_text('utf8')
 assert template.count('/*TRACE*/null')==1
 payload=json.dumps(dict(takes=takes,pics=photos,clips=audio),separators=(',',':'),ensure_ascii=False,allow_nan=False).replace('<',r'\u003c').replace('>',r'\u003e').replace('&',r'\u0026')
 dest=job/'guide.html';tmp=job/'guide.tmp.html'
 tmp.write_text(template.replace('/*TRACE*/null',payload),'utf8');tmp.replace(dest)
 return summary
if __name__=='__main__':print(build(Path(sys.argv[1])))
