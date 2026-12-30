"""Use repeated board detections to find missing openings in the illustration layer.
The measured wall layer and all DXF dimensions are intentionally untouched.
"""
from session import *
import p70_room as pr,assist,wallstudy
PROMPT='''上、下为同一室内的两个视角，青色虚线圆只表示搜索中心，可能落在空墙或遮挡物上。忽略提示圈的大小。请在圈附近核对同一个真实建筑开口，区分高窗、普通窗、玻璃门、实门、通行口，用 surrounding 的固定结构、遮挡物和开口上下边缘确认是同一个。不要把吊挂物、橱柜或单独一截窗帘当成开口。只输出 JSON，字段 kind 取 door/window/passage/none，same 取 yes/no/unknown，risk 取 clear/blocked/glare/blur/unknown，boxes 为上图、下图各自独立的归一化可见开口外框 [左,上,右,下]，每幅图左上 0,0 右下 1000,1000，各自计算，不含分隔条，不确定给 []。note 写不超过45字中文可见依据。不要估算尺寸或给出方向坐标外的其他数值。'''.replace('surrounding','周围')
def box_ok(b):
 return isinstance(b,list) and len(b)==4 and all(type(x) in (int,float)and 0<=x<=1000 for x in b)and b[2]-b[0]>42 and b[3]-b[1]>72
def parse(raw):
 v=assist.parse(raw);s=assist.fields(v,dict(kind='door/window/passage/none',same='yes/no/unknown',risk='clear/blocked/glare/blur/unknown'))
 a=v.get('boxes',[])
 if not isinstance(a,list)or len(a)!=2:a=[[],[]]
 return dict(**s,note=assist.clean(v.get('note',''),80),boxes=[b if box_ok(b)else [] for b in a])
def camera(d,i,L):
 c=d['C'][i].copy();R=d['Q'][i].copy()
 T=pr.rot(L['angle']);c[:2]=(c[:2]-L['center'])@T;R[:2]=T.T@R[:2]
 return c,R
def collect(job,L,D,cal):
 rows=[]
 for k,src in get(job/'input.json')['sources'].items():
  if k not in D:continue
  d=D[k];f=d['frame']
  events=[e for e in parse_lines(Path(src)/'coverage_p63.jsonl') if e.get('event')=='map_response' and e.get('target')in ('door','window') and box_ok(e.get('bbox')) and e.get('confidence',0)>=.60]
  if not events:continue
  clock=np.loadtxt(Path(src)/'cam0.csv',delimiter=',',ndmin=2,dtype=np.int64,usecols=(0,1))
  find={n:i for i,n in enumerate(clock[:,1])}
  for e in events:
   if e.get('seq')not in find:continue
   j=find[e['seq']];i=int(np.argmin(abs(f-j)))
   if abs(int(clock[int(f[i]),0])-int(clock[j,0]))>540000000:continue
   c,R=camera(d,i,L);a,b,h,v=e['bbox']
   xy=np.array([[(a+h)*.32,(b+v)*.24]])
   ray=R@np.r_[cv2.undistortPoints(xy,cal['K'],cal['D'])[0,0],1.]
   hits=[]
   for w in L['walls']:
    q=w['q']
    if abs(ray[q])<.18:continue
    depth=(w['z']-c[q])/ray[q]
    if not .38<depth<10:continue
    place=c+depth*ray;u=float(place[1-q])
    if w['lo']-.05<u<w['hi']+.05:hits.append((float(depth),w['id'],u,float(place[2])))
   if not hits:continue
   dist,key,u,z=min(hits)
   rows.append(dict(kind=e['target'],wall=key,u=u,level=z,k=k,i=i,f=j))
 return rows
def clusters(rows):
 groups=[]
 for item in sorted(rows,key=lambda x:(x['wall'],x['kind'],x['u'])):
  matching=[g for g in groups if g[0]['wall']==item['wall'] and g[0]['kind']==item['kind'] and abs(item['u']-np.median([x['u'] for x in g]))<(.99 if item['kind']=='window' else .66)]
  if matching:matching[0].append(item)
  else:groups.append([item])
 return sorted((g for g in groups if len(g)>1),key=lambda g:-len(g))
def choose(job,w,group,D,L,cal):
 tar=float(np.median([x['u']for x in group]))
 central=float(np.clip(np.median([x['level']for x in group]),-.5,.98)) if group[0]['kind']=='window' else -.1
 q=w['q'];P=np.array([w['z'],tar,central]);P[:2]=P[:2] if q==0 else P[1::-1]
 options=[]
 for k,d in D.items():
  for i,f in enumerate(d['frame']):
   if d['ga'][i]>8:continue
   c,R=camera(d,i,L)
   delta=P-c
   direction=R.T@delta
   dist=np.linalg.norm(delta);cs=abs(delta[q])/dist
   if direction[2]<.9 or not 1.2<dist<8 or cs<.49:continue
   uv=cv2.projectPoints(direction.reshape(1,3),np.zeros(3),np.zeros(3),cal['K'],cal['D'])[0][0,0]
   if not 68<uv[0]<572 or not 50<uv[1]<426:continue
   # Discard rays that would pass through a wall closer to the camera.
   if occluded(L,w,c,delta):continue
   gaps=[abs(int(f)-x['f']) for x in group if x['k']==k]
   if not gaps or min(gaps)>185:continue
   score=np.linalg.norm((uv-[320.,225.])/[340.,260.])+.105*abs(dist-3.1)+.62*(1-cs)+min(gaps)*.0022
   options.append((float(score),dict(k=k,i=i,f=int(f),uv=np.round(uv).astype(int).tolist()),c))
 choice=[]
 for score,x,c in sorted(options,key=lambda v:v[0])[:55]:
  if choice and (np.linalg.norm(choice[0][2]-c)<.225 or (x['k']==choice[0][1]['k'] and abs(x['f']-choice[0][1]['f'])<15)):continue
  image=cv2.imdecode(np.fromfile(job/x['k']/'frames'/('%06d.jpg'%x['f']),np.uint8),1)
  if image is None or cv2.Laplacian(cv2.cvtColor(image,cv2.COLOR_BGR2GRAY),cv2.CV_64F).var()<13:continue
  choice.append((image,x,c))
  if len(choice)==2:break
 if len(choice)!=2:return
 views=[a[1]for a in choice]
 parts=[]
 for im,x,c in choice:
  uv=tuple(x['uv'])
  for ang in range(0,360,24):
   cv2.ellipse(im,uv,(42,42),0,ang,ang+13,(20,36,39),3,cv2.LINE_AA)
   cv2.ellipse(im,uv,(42,42),0,ang,ang+13,(186,244,52),1,cv2.LINE_AA)
  parts.append(im)
 image=np.vstack([parts[0],np.full((8,640,3),24,np.uint8),parts[1]])
 return dict(kind=group[0]['kind'],wall=w['id'],u=tar,level=central,views=views,logframes=[[x['k'],x['f']]for x in group]),cv2.imencode('.jpg',image,[cv2.IMWRITE_JPEG_QUALITY,94])[1].tobytes()
def occluded(L,w,c,delta):
 for wall in L['walls']:
  if wall['id']==w['id']:continue
  a=wall['q'];denom=delta[a]
  if abs(denom)<.001:continue
  t=(wall['z']-c[a])/denom
  if .05<t<.93 and wall['lo']+.12<c[1-a]+t*delta[1-a]<wall['hi']-.12:return True
 return False
def propose(job,d,display,D):
 L=d['layout'];cal=pr.calibration(pr.CAL)[0]
 rows=collect(job,L,D,cal)
 for g in clusters(rows):
  w=next(x for x in L['walls']if x['id']==g[0]['wall'])
  wall=next(x for x in display if x['id']==w['id'])
  u=float(np.median([x['u']for x in g]))
  if any(v['a']-.38<u<v['b']+.38 for v in wall['parts']):continue
  pair=choose(job,w,g,D,L,cal)
  if pair:yield w,pair
def supplement(job,d,display,D,review,solver):
 rows=[]
 if review is None or not review.enabled:return rows
 for w,(task,image) in propose(job,d,display,D):
  if len(rows)>=5 or review.stopped:break
  label='F%02d'%(len(rows)+1)
  file=job/'cards'/(label+'.jpg')
  file.write_bytes(image)
  result=review.review('巡检定位复核',PROMPT,[image],parse)
  rec=dict(id=label,task=task,sha=sha(file),review=result,reason='未取得可用的双视角判断。')
  rows.append(rec)
  if not result:continue
  # Model boxes are not used as geometry. Support has to come from independent image lines.
  if result['kind']!=task['kind'] or result['same']!='yes' or result['risk'] in ('blur','unknown'):
   rec['reason']='双视角未确认同一开口，保留为待核位置。'
   continue
  match=solver(job,task,w,d['layout'],D,task['kind'])
  if not match and task['kind']=='window' and task['level']>.52:
   match=solver(job,task,w,d['layout'],D,task['kind'],high_check=True)
  if not match or match['views']<4 or match.get('match',0)<3 or not match['a']<task['u']<match['b']:
   rec['reason']='模型识别到开口，框线共视不足，暂不上图。'
   continue
  if result['risk'] in ('blocked','glare') and match['views']<6:
   rec['reason']='存在遮挡或反光，需增加不同机位的框线证据。'
   continue
  rec['match']=match
  rec['reason']='边界与已有构件冲突，未采用。'
 return rows
if __name__=='__main__':
 root=Path(sys.argv[1]);doc=get(root/'evidence.json');data=pr.load(root)
 review=assist.Reviewer(root,'--review' in sys.argv)
 for j,(wall,(pair,image)) in enumerate(propose(root,doc,get(root/'assembly.json')['walls'],data)):
  if j>=5:break
  (Path('work')/('opening%d.jpg'%j)).write_bytes(image)
  result=review.review('巡检定位复核',PROMPT,[image],parse)
  print(wall['id'],round(pair['u'],2),[x['f']for x in pair['views']],str(result)[:265])
