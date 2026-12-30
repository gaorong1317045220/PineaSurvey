"""Build an offline, portable project report with frame provenance and rotatable measured samples."""
from session import *
import assist,fieldlog,p70_room,base64,structure,designer,sceneio
from html import escape
def jpg(blob):return 'data:image/jpeg;base64,'+base64.b64encode(blob).decode('ascii')
def crosscheck(entry,doc,job):
 if doc is not None:
  layout=doc['layout']
  T=p70_room.rot(layout['angle']); o=np.array(layout['center'])
  tracks={}
  for k in entry:
   d=dict(np.load(job/(k+'.npz')))
   tracks[k]={'C':d['C'],'t':d['t'],'frame':d['frame'],'L':d['L']}
  return d['X'],tracks,np.vstack([v['L']for v in tracks.values()]),T,o,True
 return None
def visual(entry,job,doc,relative,rev=None):
 bundle=crosscheck(entry,doc,job)
 if not bundle:
  if not relative:return None
  tracks=relative['tracks'];X=relative['X'];L=relative['L'];o=np.median(np.vstack([t['C'][:,:2] for t in tracks.values()]),axis=0)
  T=np.eye(2);metric=False
 else:X,tracks,L,T,o,metric=bundle
 def place(Y):
  xy=(Y[:,:2]-o)@T
  return np.c_[xy,Y[:,2]]
 X=place(X);L=place(L)
 X=X[np.isfinite(X).all(axis=1)]
 if len(X)<50:return None
 C=place(np.vstack([q['C']for q in tracks.values()]))
 scale=max(.01,np.percentile(np.linalg.norm(X[:,:2],axis=1),95))
 if not metric:
  T=p70_room.rot(p70_room.direction(X[:,:2]*8/scale,X[:,:2]*8/scale))
  X[:,:2]=X[:,:2]@T;C[:,:2]=C[:,:2]@T
 cloudlen=len(X)
 xmin,ymin,zmin=np.percentile(X,1.4,axis=0)
 xmax,ymax,zmax=np.percentile(X,98.6,axis=0)
 # Keep data inside the main observed region rather than plotting distant sky or reflections.
 def cut(Y):
  return Y[(Y[:,0]>xmin)&(Y[:,0]<xmax)&(Y[:,1]>ymin)&(Y[:,1]<ymax)&(Y[:,2]>=zmin)&(Y[:,2]<=zmax)]
 X=cut(X);L=cut(L)
 if len(X)<12:return None
 def compact(Q,n=23500):
  if len(Q)>n:Q=Q[np.sort(np.random.default_rng(62).choice(len(Q),n,False))]
  return Q.round(4).tolist()
 routes=[]
 for k,q in tracks.items():
  delta=np.diff(q['t'])
  chunks=np.split(np.arange(len(q['C'])),np.where(delta>1.15)[0]+1)
  P=place(q['C'])
  routes.append(dict(k=k,xy=compact(P,len(P)+1),t=q['t'].round(3).tolist(),frames=q['frame'].astype(int).tolist(),cuts=[int(v[0])for v in chunks[1:]]))
 lines=[];zones=[];openings=[];base=[]
 if metric:
  layout=doc['layout']
  lines=[[r['a'][0],r['a'][1],r['b'][0],r['b'][1],r['state']]for r in doc['segments']]
  x,y=layout['grid'];base=[x,y]
  for i,(a,b) in enumerate(zip(x,x[1:])):
   for j,(c,d) in enumerate(zip(y,y[1:])):
    zones.append([(a+b)/2,(c+d)/2,doc['zones'].get(f'{i}-{j}','待核分区')])
  for k,r in doc['openings']:
   w=next(v for v in layout['walls'] if v['id']==k)
   a,b=p70_room.point(w,r['a']),p70_room.point(w,r['b'])
   openings.append(dict(a=a.tolist(),b=b.tolist(),kind=r['kind'],task=r['task'],views=len(r['views']),width=round(float(np.linalg.norm(b-a)),3),verified=bool(r.get('verified_clear_width'))))
  bounds=[x[0],y[0],x[-1],y[-1]]
 else:bounds=[float(xmin),float(ymin),float(xmax),float(ymax)]
 display=structure.make(job,doc,rev) if metric else None
 return dict(points=compact(X),rays=compact(L,5000),total=cloudlen,tracks=routes,registered=sum(len(r['xy'])for r in routes),metric=metric,bounds=bounds,bz=[float(zmin),float(zmax)],zones=zones,lines=lines,openings=openings,base=base,structure=display)
def evidence(job,doc,beams):
 rows=[]
 if doc:
  spec=get(job/'batch.json')
  for task in spec['tasks']:
   id=task['id']; r=doc['ai'].get(id,{})
   card=job/'cards'/(id+'.jpg')
   if not card.exists() or task['sha']!=sha(card):continue
   rows.append(dict(id=id,img=jpg(card.read_bytes()),kind='多视角',tag=task['wall'],valid=bool(r),subject=fieldlog.TARGET.get(r.get('opening'),{'wall':'墙面','glass':'玻璃','screen':'显示屏','desk':'台面','cabinet':'柜体','rack':'货架','window':'窗框','door':'房门'}.get(r.get('surface'),'边界复核')),risk=fieldlog.RISK.get(r.get('risk'),{'reflection':'反光'}.get(r.get('risk'),doc['status'].get(id,'未判读'))),note=r.get('evidence') or '此组只保留原始画面。',effect=doc['actions'].get(id,'没有采用模型判断'),move=r.get('action',''),frames='  /  '.join(f"片段 {int(v['k'][1:])+1} · 帧 {v['f']}" for v in task['views'])))
  for s in read_json(job/'opening_support.json'):
   if not isinstance(s,dict):continue
   t=s['task'];answer=s.get('review') or {};label=s['id']
   file=job/'cards'/(label+'.jpg')
   if not file.exists() or sha(file)!=s['sha']:continue
   rows.append(dict(id=label,img=jpg(file.read_bytes()),kind='多视角',tag=t['wall'],valid=bool(answer),
     subject='回查'+fieldlog.TARGET.get(t['kind'],'开口'),risk=fieldlog.RISK.get(answer.get('risk'),'待核'),
     note=answer.get('note') or '未取得识别结果。',effect=s['reason'],move='青圈只标搜索位置。请拍全固定外框，对照相邻墙角复核。' if not s.get('used') else '请核对实际框位及净宽，示意图上的高度不能代替尺量。',
     frames='  /  '.join(f"片段 {int(v['k'][1:])+1} · 帧 {v['f']}" for v in t['views'])))
 for k,d in beams.items():
  for b in d['items']:
   a=b.get('answer')or{}
   surf={'solid':'实体表面','glass':'玻璃','mirror':'镜面','furniture':'家具或前景','screen':'显示屏','unknown':'材质待定'}.get(a.get('surface'),'光斑复核')
   risk='未见明显反光' if a.get('risk')=='clear' else fieldlog.RISK.get(a.get('risk'),'本机候选')
   if a.get('reject'):effect='剔除附近约 0.15 秒的定尺和墙面支持样本。'
   elif a.get('spot')=='visible':effect='继续接受几何校验，材质判断本身不能确定墙体或尺寸。'
   else:effect='没有足够的模型证据作取舍，保留本机校验。'
   rows.append(dict(img=jpg((job/k/b['view']).read_bytes()),id=str(b['frame']),tag='片段 '+str(int(k[1:])+1),kind='激光光斑',valid=bool(a),subject=surf,risk=risk,note=a.get('note','未进行面壁判读。'),effect=effect,move='左侧是原画面标圈，右侧是原像素局部放大。',frames='光斑投影残差 %.2f px'%b['residual']))
 return rows
def bind(job,man,summary,takes,sites,styles,doc,relative,reason,checks=None,rev=None):
 model=visual(list(summary),job,doc,relative,rev)
 checkset=checks or {}
 if not checkset:
  checkset={k:get(job/k/'glare.json')for k in summary if (job/k/'glare.json').is_file() and summary[k].get('metric')}
 risks=doc['alerts'][:24] if doc else []
 audit=evidence(job,doc,checkset)
 total=sum(t['frames']for t in takes)
 mode='定尺草图' if doc else '相对轮廓' if model else '现场手记'
 info=dict(name='松果智能量房仪',created=time.strftime('%Y-%m-%d %H:%M'),sources=[t['name']for t in takes],metric=bool(doc),mode=mode,
  frames=total,rooms=list(dict.fromkeys([s for t in takes for s in t['zones']]))or list((doc or {}).get('zones',{}).values()),
  shots=sum(len(t['events'])for t in takes),online=man['online'],why=reason,
  points=model['total'] if model else 0,registered=model['registered'] if model else 0,
  board=sum(t['ai'] for t in takes),voice=sum(t['asked'] for t in takes),beams=sum(q['candidates']for q in checkset.values()),
  excluded=sum(len(q['reject_times'])for q in checkset.values()),sitereview=len(sites),
  review=sum(bool(r['valid'])for r in audit),multi=sum(r['kind']=='多视角' and r['valid']for r in audit),
  styles=len(styles),todo=len(risks),ai=bool(any(r['valid']for r in audit) or sites or styles),
  referenced=bool(read_json(job/'registered.json').get('source')=='verified_sparse'),
  mixed=bool(doc and any(not v.get('metric') for v in summary.values())))
 put(job/'journal.json',takes);put(job/'sites.json',sites)
 # Attach only the source views of entries. The shareable report carries no drive paths or executable code from the model.
 pictures={}
 def attach(k,f):
  idx=k+'_'+str(f)
  if idx not in pictures:pictures[idx]=jpg(fieldlog.photo(job,k,f))
  return idx
 for t in takes:
  for r in t['events']:r['img']=attach(r['k'],r['f'])
 for r in sites:
  r['img']=attach(r['k'],r['f'])
  r.update(place=fieldlog.PLACES.get(r['result']['place'],'未定'),risk=fieldlog.RISK.get(r['result']['risk'],'待查'),subject=fieldlog.TARGET.get(r['result']['target'],'室内'))
 for s in styles:s['imgs']=[attach(k,f)for k,f in s['views']]
 data=dict(job=info,takes=takes,sites=sites,styles=styles,model=model,alerts=risks,audit=audit,pics=pictures)
 if model and model['metric']:
  parts=[r for w in model['structure']['walls']for r in w['parts']]
  info.update(doors=sum(r['kind']=='door' for r in parts),windows=sum(r['kind']=='window' for r in parts),suggested=sum(r['tier']!='frame' for r in parts))
 designer.populate(job,data,rev)
 return write(job,data)
def write(job,data):
 info=data['job']
 import replay
 info.pop('guidance',None)
 try:
  g=replay.build(job)
  if g:info['guidance']=g
 except (OSError,KeyError,ValueError,IndexError,TypeError,AttributeError,OverflowError) as e:
  print('提示回放不可用，原片仍在本机',type(e).__name__)
 info['visual_queries']=sum(t.get('looked',0) for t in data['takes'])
 stats=read_json(job/'metrics.json')
 checks=[]
 for k,src in read_json(job/'input.json').get('sources',{}).items():
  status=read_json(Path(src)/'quality63.json').get('status',{})
  m=stats.get(k,{})
  if 'median_m' in m and 'p90_m' in m:
   checks.append(dict(count=int(m['check']),med=round(float(m['median_m'])*100,1),p90=round(float(m['p90_m'])*100,1),cal=status.get('laser_extrinsics_verified')))
 if checks:info['checkdepth']=checks
 sceneio.export(job,data,jpg)
 info['renders']=sum('render' in s for s in data.get('styles',[]))
 templ=(Path(__file__).parent/'book.html').read_text(encoding='utf8').replace('/*ROOMS*/',(Path(__file__).parent/'rooms.js').read_text(encoding='utf8'))
 raw=json.dumps(data,separators=(',',':'),ensure_ascii=False,allow_nan=False).replace('<',r'\u003c').replace('>',r'\u003e').replace('&',r'\u0026')
 assert templ.count('/*MODEL*/null')==1
 outfile=job/'survey.html'
 temp=job/'survey.tmp.html';temp.write_text(templ.replace('/*MODEL*/null',raw),encoding='utf8')
 temp.replace(outfile);put(job/'project.json',info)
 return info
