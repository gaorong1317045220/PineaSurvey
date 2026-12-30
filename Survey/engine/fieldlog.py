"""Link every speech/inspection entry back to a source frame, not to the network reply time."""
from session import *
import assist
import replay
from collections import Counter
TARGET={'wall':'墙面','door':'房门','window':'窗框','glass':'玻璃','corner':'墙角','other':'其他区域'}
RISK={'glare':'反光','blocked':'有遮挡','uncertain':'待确认','blur':'画面模糊','unknown':'待复核','partial':'局部可见','cut':'出框','clear':'边界可见','edge':'接近边界','double':'疑似重影'}
SIDE={'left':'左侧','right':'右侧','top':'顶部','bottom':'下沿','multiple':'多侧','none':''}
PLACES={'office':'办公区','workshop':'设备区','hall':'通道','corridor':'走廊','living':'起居区','bedroom':'卧室','kitchen':'厨房','bathroom':'卫浴','other':'其他空间','unknown':'待定'}
def marks(src,k,raw):
 cs=np.loadtxt(src/'cam0.csv',delimiter=',',ndmin=2,usecols=(0,1),dtype=np.int64)
 clock=cs[:,0];fnum={int(seq):i for i,seq in enumerate(cs[:,1])}
 if not len(clock):raise ValueError('未找到帧')
 def closest(stamp):
  i=int(np.clip(np.searchsorted(clock,stamp),0,len(clock)-1))
  return i-1 if i>0 and abs(int(clock[i])-stamp)>abs(int(clock[i-1])-stamp) else i
 rows=[];mark_requests=[]
 def add(d,kind,text):
  if not text:return
  idx=fnum.get(d.get('seq'),None)
  if idx is None:
   stamp=d.get('ts_ns') or clock[0]+float(d.get('t',0))*1e9
   idx=closest(stamp)
  rows.append(dict(k=k,f=idx,seq=int(cs[idx,1]),t=round((int(clock[idx])-int(clock[0]))/1e9,3),kind=kind,label=assist.clean(d.get('label',''),20),text=assist.clean(text,145),trace=d.get('event','')))
 for rec in raw:
  cat=rec.get('event')
  if cat=='zone_mark':add(rec,'分区',rec.get('label',''))
  elif cat=='field_mark':add(rec,'留点','手动标记，回看这个视角')
  elif cat=='handle_action':
   # A gesture alone is not proof of a range, a cloud reply or a completed rescan.
   action=rec.get('action')
   if action=='mark':mark_requests.append(rec)
   if action=='check':add(rec,'检查遗漏','手柄上拨，回看当时检查覆盖的视角')
   if action=='sweep':add(rec,'扫测请求','手柄下拨长按，实际斜距以测距回执为准')
  elif cat=='omni_reply':
   image=str(rec.get('model','')).startswith('MiniCPM-V') or bool(rec.get('check'))
   if rec.get('text'):add(rec,'主动看图' if image else '语音手记',rec['text'])
   elif rec.get('reason'):add(rec,'语音状态',{'local_boundary_filter':'室内边界复核未通过','TimeoutError':'等待回答超时，未收到回复'}.get(rec.get('reason'),'本轮问答未完成'))
  elif cat=='map_response':
   note=replay.explain(rec)
   if not rec.get('fresh'):note+='，回看原视角'
   add(rec,'面壁巡检',note)
  elif cat=='command' and rec.get('intent') in ('window','door'):add(rec,'本地口令','标记'+TARGET[rec['intent']])
  elif cat=='verified':add(rec,'补扫确认','已复核同一目标的另一视角')
  elif cat=='review' and rec.get('rows'):add(rec,'离场清单','；'.replace('；',' · ').join(str(a)for a in rec['rows'][:3]))
  elif cat in ('map_fail','map_discarded'):add(rec,'巡检状态','未采纳该视角，保留原图')
 with (src/'laser0.csv').open('r',encoding='utf-8-sig')as f:
  next(f,None)
  for row in f:
   fields=row.rstrip().split(',')
   if len(fields)>4 and fields[4]=='2':
    add(dict(ts_ns=int(fields[0]),event='manual_ray'),'手动斜距','%.3f m · 仪器到落点，非门宽'%(int(fields[2])/1000.))
 # Even when no range is returned, preserve the exact frame of a physical
 # centre press. A nearby range or marker keeps its own original timestamp.
 recorded={r['f'] for r in rows if r['kind'] in ('手动斜距','留点')}
 for rec in mark_requests:
  add(rec,'留点','中键标记了此视角。仅记录画面，未在此帧确认斜距。')
  if rows[-1]['f'] in recorded:rows.pop()
 zones=sorted((r for r in rows if r['kind']=='分区'),key=lambda r:r['t'])
 for r in rows:
  active=[z for z in zones if z['t']<=r['t']]
  if active:r['label']=active[-1]['label']
 return sorted(rows,key=lambda r:r['t'])
def make(job,m,summary):
 data=[]
 for k,s in m['sources'].items():
  src=Path(s);d=job/k;state=read_json(src/'quality63.json').get('status',{})
  events=list(parse_lines(src/'coverage_p63.jsonl'))
  rows=marks(src,k,events)
  a=summary[k]
  regs=list(dict.fromkeys(v['label']for v in rows if v['kind']=='分区' and v['label']!='自动分区'))
  images=sorted((d/'frames').glob('*.jpg'))
  # Even a stationary or short test has an inspectable frame.
  if not images:images=[d/'input/images/000000.jpg']
  cams=np.loadtxt(src/'cam0.csv',delimiter=',',ndmin=2,usecols=(0,1),dtype=np.int64)
  for i in sorted(set(np.linspace(0,len(images)-1,min(5,len(images)),dtype=int))):
   j=int(images[i].stem);ts=round((int(cams[j,0])-int(cams[0,0]))/1e9,3)
   if any(abs(r['t']-ts)<1 for r in rows):continue
   lab=next((r['label'] for r in rows[::-1] if r['kind']=='分区'and r['t']<=ts),'')
   rows.append(dict(k=k,f=j,seq=int(cams[j,1]),t=ts,kind='原始视角',label=lab,text='本地回看片段',trace='sample'))
  data.append(dict(k=k,name=src.name,events=sorted(rows,key=lambda v:v['t']),zones=regs,duration=a['camera'].get('span_s',0),fps=a['camera']['hz'],frames=a['camera']['n'],imu=a['imu']['n'],laser=a['laser']['n'],dropped=state.get('dropped'),manual=a['laser_flags'].get('2',0),check=state.get('stop_cause',''),ai=sum(v.get('event')=='map_response' for v in events),asked=sum(v['kind']=='语音手记' for v in rows),looked=sum(v['kind']=='主动看图' for v in rows),metric=a.get('metric',False),why=a.get('why',''),rich=state.get('hardware')=='RM01_V3_R2'))
 return data
def photo(job,k,f):
 return (job/k/'input/images'/('%06d.jpg'%f)).read_bytes()
def scene_review(job,takes,review):
 pics=[]
 for take in takes:
  seeds=[i for i in take['events'] if i['kind'] in ('留点','语音手记','主动看图','手动斜距','原始视角')]
  queue=[]
  for r in seeds:
   if not queue or all(abs(r['t']-old['t'])>4 for old in queue):queue.append(r)
  if not queue:continue
  for i in (np.linspace(0,len(queue)-1,min(len(queue),3),dtype=int) if len(queue)>1 else [0]):
   r=queue[i]
   if len(pics)>=5:break
   ans=review.review('空间回看',assist.SITE,[photo(job,r['k'],r['f'])],assist.parse_site)
   if ans:pics.append(dict(k=r['k'],f=r['f'],t=r['t'],result=ans))
 return pics
def style(job,review,takes,doc,sites,style_id=0):
 if not review.enabled:return None
 candidates=[(r['k'],r['f']) for r in sites if r['result']['risk'] not in ('blur','blocked')]
 if not candidates:candidates=[(a['k'],a['f'])for t in takes for a in t['events'] if a['kind']=='原始视角']
 if not candidates:return None
 poses=list(dict.fromkeys((candidates[len(candidates)//2],candidates[0])))[:2]
 uses=list(dict.fromkeys(list((doc or {}).get('zones',{}).values())+[PLACES.get(s['result']['place'],'待定')for s in sites]))
 theme=assist.STYLES[style_id]
 prompt=assist.DESIGN+'\\n风格方向为'+theme+'。视觉候选用途为'+('、'.join(uses) or '待辨认')+'。照片是不同方向的参考，避免改动结构。'
 out=review.review('风格提案',prompt,[photo(job,k,f) for k,f in poses],assist.parse_design)
 if out:
  out.update(theme=theme,source=assist.MODEL,views=poses)
  put(job/('style_%d.json'%style_id),out)
 return out
if __name__=='__main__':
 job=Path(sys.argv[1])
 with core.guard(job):
  m=get(job/'input.json')
  summary={k:get(job/k/'ready.json')for k in m['sources']}
  takes=make(job,m,summary);put(job/'journal.json',takes)
  print([(t['name'],len(t['events']),t['ai'],t['manual'])for t in takes])
  rev=assist.Reviewer(job,True)
  sites=scene_review(job,takes,rev);put(job/'sites.json',sites)
  for j in range(3):
   print(style(job,rev,takes,get(job/'evidence.json'),sites,j))
