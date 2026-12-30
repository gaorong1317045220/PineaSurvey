"""Automatic orthogonal line hypotheses and multi-view image selection. No room-specific input."""
from p70 import get,put,calibration,CAL,sha
from pathlib import Path
import numpy as np, cv2, json, math,hashlib
from scipy.ndimage import gaussian_filter1d
from scipy.signal import find_peaks
from geometry6 import norm,unit
def rot(deg):
 a=np.radians(deg);return np.array([[np.cos(a),np.sin(a)],[-np.sin(a),np.cos(a)]])
def direction(X,L):
 # Limit the influence of dense foreground and repeated stationary returns.
 scores=[]
 for pts in (X,L):
  p=pts[np.unique(np.round(pts/.045),axis=0,return_index=True)[1]]
  v=[]
  for a in np.arange(-45,45,.5):
   z=p@rot(a)
   v.append(sum(np.sum(gaussian_filter1d(np.histogram(w,range=(-35,35),bins=1000)[0].astype(float),1.6)**2) for w in z.T))
  scores.append((v-np.mean(v))/max(.00001,np.std(v)))
 return float(-45+.5*np.argmax(np.sum(scores,axis=0)))
def votes(X,L,q):
 paths=[X,L]
 start,stop=np.percentile(np.vstack(paths)[:,q],[.25,99.75])
 if stop-start<1.5 or stop-start>65:raise ValueError('空间范围退化，请补拍墙角及对面墙')
 edges=np.arange(start-.55,stop+.6,.05)
 total=np.zeros(len(edges)-1)
 for A in paths:
  # cap one vote per 0.25m along each side for each depth bin
  xy=np.unique(np.floor(A[:,[q,1-q]]/[.05,.25]),axis=0)
  c=gaussian_filter1d(np.histogram(xy[:,0]*.05+.025,edges)[0].astype(float),1.9)
  total+=c/max(c.max(),.001)
 modes=[]
 for i in find_peaks(total,distance=10)[0]:
  z=edges[i]+.025
  groups=[A[abs(A[:,q]-z)<.19] for A in paths]
  spans=[np.ptp(np.percentile(A[:,1-q],[3,97])) if len(A)>4 else 0. for A in groups]
  bins=[len(np.unique(np.floor(A[:,1-q]/.28))) for A in groups]
  if min(bins)<3 or max(spans)<1.2:continue
  modes.append((float(z),float(total[i]),float(max(spans)),min(bins)))
 return modes
def axes(X,L,C,starts=None):
 out=[]
 for q in (0,1):
  modes=votes(X,L,q)
  lo,hi=np.percentile(C[:,q],[1,99])
  def outer(sign,c):
   options=[v for v in modes if (v[0]-c)*sign>.22 and v[1]>.33 and v[2]>1.3]
   if not options:raise ValueError('没有对墙证据，无法自动闭合，请沿四周补拍')
   best=max(options,key=lambda v:v[1]*min(v[2],7)**.55)
   strong=[v for v in options if v[1]>.43*best[1] and v[2]>.5*best[2] and abs(v[0]-best[0])<1.25]
   return max(strong,key=lambda v:v[0]*sign)[0]
  out.append((outer(-1,lo),outer(1,hi),modes))
 result=[]
 for q,(a,b,modes) in enumerate(out):
  step=out[1-q][1]-out[1-q][0]
  vals=[a,b]
  for z,score,span,n in sorted(modes,key=lambda v:-v[1]):
   if min(abs(z-y) for y in vals)<1.7 or score<.64 or span<.58*step or n<6:continue
   if not a<z<b:continue
   if min(sum(C[:,q]<z-.6),sum(C[:,q]>z+.6))<max(1,len(C)*.07):continue
   if starts is not None:
    v=L[:,q]-z;w=starts[:,q]-z
    ii=np.where((v*w<0)&(abs(v)>.24)&(abs(w)>.24))[0]
    pierce=starts[ii,1-q]+(L[ii,1-q]-starts[ii,1-q])*w[ii]/(w[ii]-v[ii])
    if len(np.unique(np.floor(pierce/.4)))*.4>.47*step or len(ii)>1.55*sum(abs(v)<.16):continue
   vals.append(z)
  for i,sign in enumerate((-1,1)):
   # Seek a farther return band if many beams pass the foreground peak.
   v=L[:,q]*sign;edge=vals[i]*sign
   if sum(v>edge+.22)>.08*len(v):
    loc=np.arange(edge+.08,edge+.83,.025)
    density=[len(np.unique(np.floor(L[abs(v-u)<.12,1-q]/.28)))+min(12,sum(abs(v-u)<.12)/20) for u in loc]
    if max(density)>=12:vals[i]=float(sign*loc[np.argmax(density)])
  result.append(sorted(vals))
 return result
def supported(nl,nx):return nl>=3 and nx>=4
def load(job):
 names=list(get(job/'input.json')['sources'])
 return {k:dict(np.load(job/(k+'.npz'))) for k in names}
def collect(data):
 X=next(iter(data.values()))['X']
 L=np.vstack([v['L'] for v in data.values()])
 C=np.vstack([v['C'] for v in data.values()])
 center=np.median(C[:,:2],axis=0)
 def xy(Y):
  p=Y[:,:2]-center
  return p[norm(p)<30]
 X=xy(X);L=xy(L);C=xy(C)
 theta=direction(X,L);T=rot(theta)
 return center,theta,X@T,L@T,C@T
def segments(grid):
 sides=[]
 for q in (0,1):
  for j,z in enumerate(grid[q]):
   for lo,hi in zip(grid[1-q],grid[1-q][1:]):
    sides.append(dict(id='W%02d'%(len(sides)+1),q=q,z=z,lo=lo,hi=hi,inner=0<j<len(grid[q])-1))
 return sides
def point(w,s):return np.array([w['z'],s] if w['q']==0 else [s,w['z']])
def crossings(w,data,origin,T):
 visits=[]
 for k,d in data.items():
  C=(d['C'][:,:2]-origin)@T
  q=w['q'];x=C[:,q]-w['z'];times=d['t']
  for i in np.flatnonzero((x[:-1]*x[1:]<=0)&(np.diff(times)<.92)&(np.abs(np.diff(x))>1e-4)):
   if i<2 or i+2>=len(C):continue
   r=np.where(abs(times-times[i])<3.)[0]
   if np.min(x[r])>-.32 or np.max(x[r])<.32:continue
   u=C[i,1-q]+(C[i+1,1-q]-C[i,1-q])*x[i]/(x[i]-x[i+1])
   if w['lo']<u<w['hi']:visits.append(dict(k=k,i=int(i),u=float(u)))
 return visits

def review_views(job,wall,target,data,o,T,board,role):
 K=calibration(CAL)[0]['K'];views=[]
 xy=point(wall,target)@T.T+o
 for k,d in data.items():
  center=d['C'];delta=xy-center[:,:2];dist=norm(delta)
  z=np.median(center[:,2])+(.51 if wall['inner'] else .06)
  rays=np.einsum('nji,nj->ni',d['Q'],np.c_[delta,z-center[:,2]])
  uv=rays[:,:2]/np.maximum(.1,rays[:,2:])*K.diagonal()[:2]+K[:2,2]
  cosine=abs((unit(delta)@T)[:,wall['q']])
  ok=(dist>1.35)&(dist<8.8)&(rays[:,2]>1)&(uv[:,0]>58)&(uv[:,0]<582)&(uv[:,1]>28)&(uv[:,1]<452)&(cosine>.39)
  for idx in np.flatnonzero(ok):
   xy0=center[idx,:2];v=uv[idx];j=int(d['frame'][idx])
   reward=max([.38 for a in board[k] if a['index'] is not None and abs(a['index']-j)<18]+[0])
   cost=norm(v-[320,212])/270+.13*abs(dist[idx]-3.3)+.9*(1-cosine[idx])+d['ga'][idx]/16-reward
   views.append((float(cost),k,int(idx),j,v.round().astype(int).tolist(),xy0.tolist()))
 if not views:return []
 views.sort();best=views[0]
 others=[v for v in views[1:] if norm(np.subtract(v[-1],best[-1]))>.32 and (v[1]!=best[1] or abs(v[3]-best[3])>20)]
 if not others:return []
 second=min(others,key=lambda v:v[0]+.20*(v[1]==best[1])-.1*min(2,norm(np.subtract(v[-1],best[-1]))))
 return [dict(k=k,i=i,f=f,uv=uv) for _,k,i,f,uv,_ in [best,second]]
def rechecks(data,board,walls,o,T):
 # Board boxes are hints. Intersect their bearings with the nearest candidate plane,
 # then search for two other views. Never infer a distance from a MAP response.
 K=calibration(CAL)[0]['K']
 for k,items in board.items():
  d=data[k]
  for v in items:
   box=v.get('bbox')
   if v.get('index') is None or not isinstance(box,list) or len(box)!=4 or v.get('issue')!='cut':continue
   i=int(np.argmin(abs(d['frame']-v['index'])))
   if abs(int(d['frame'][i])-v['index'])>15:continue
   xy=np.mean(np.array(box).reshape(2,2),axis=0)*[.64,.48]
   c=(d['C'][i,:2]-o)@T
   ray=(d['Q'][i]@np.r_[(xy-K[:2,2])/K.diagonal()[:2],1])[:2]@T
   choices=[]
   for w in walls:
    q=w['q']
    if abs(ray[q])<.2:continue
    r=(w['z']-c[q])/ray[q];u=c[1-q]+r*ray[1-q]
    if r>.45 and w['lo']<u<w['hi']:choices.append((r,w['id'],u))
   if choices:
    _,target,along=min(choices)
    v['projected_wall']=target;v['along']=float(along)
def prepare(job):
 import p70_ai as ai
 data=load(job);o,theta,X,L,C=collect(data);T=rot(theta)
 A=(np.vstack([d['origin'] for d in data.values()])[:,:2]-o)@T
 if len(A)!=len(L):
  ll=np.vstack([d['L'] for d in data.values()]);A=A[norm(ll[:,:2]-o)<30]
 grid=axes(X,L,C,A)
 walls=segments(grid)
 board={k:get(job/k/'ready.json').get('board_reviews',[]) for k in data}
 rechecks(data,board,walls,o,T)
 tasks=[];cards=job/'cards';cards.mkdir(exist_ok=True)
 for w in walls:
  w['cross']=crossings(w,data,o,T) if w['inner'] else []
  w['requests']=[]
  targets=[]
  for hit in w['cross']:
   if all(abs(hit['u']-x)>.9 for _,x in targets):targets.append(('passage',hit['u']))
  for reviews in board.values():
   for v in reviews:
    if v.get('projected_wall')==w['id'] and all(abs(v['along']-x)>.65 for _,x in targets):
     targets.append(('revisit',v['along']))
  s=np.linspace(w['lo'],w['hi'],13)
  cnt=np.array([sum((abs(L[:,w['q']]-w['z'])<.18)&(abs(L[:,1-w['q']]-v)<.45)) for v in s])
  for role,index in [('boundary',2+np.argmax(cnt[2:11])),('missing',2+np.argmin(cnt[2:11]))]:
   if all(abs(s[index]-x)>.95 for _,x in targets):targets.append((role,s[index]))
  for role,u in targets:
   if len(tasks)>=20:break
   views=review_views(job,w,u,data,o,T,board,role)
   if len(views)!=2:continue
   cid='A%02d'%(len(tasks)+1)
   pics=[]
   for v in views:
    path=job/v['k']/'frames'/('%06d.jpg'%v['f'])
    im=cv2.imdecode(np.fromfile(path,np.uint8),1)
    cv2.circle(im,v['uv'],16,(0,0,0),4,cv2.LINE_AA);cv2.circle(im,v['uv'],16,(0,222,255),2,cv2.LINE_AA)
    pics.append(im)
   path=cards/(cid+'.jpg')
   buf=cv2.imencode('.jpg',np.hstack(pics),[cv2.IMWRITE_JPEG_QUALITY,91])[1].tobytes()
   if not path.exists():path.write_bytes(buf)
   if hashlib.sha256(buf).hexdigest()!=sha(path):raise ValueError('预览与本批次不一致，请新建作业')
   tasks.append(dict(id=cid,wall=w['id'],role=role,u=float(u),views=views,sha=sha(path),prompt=ai.prompt(role)))
   w['requests'].append(cid)
 if not tasks:print('没有可靠的双视角，跳过云端判读')
 layout=dict(center=o,angle=theta,grid=grid,walls=walls,board=board)
 put(job/'layout.json',layout)
 manifest=dict(job=get(job/'input.json')['id'],layout=sha(job/'layout.json'),model=ai.MODEL,tasks=tasks)
 if (job/'batch.json').exists() and get(job/'batch.json')!=manifest:raise ValueError('已有复核批次，请保留旧作业并另建新任务')
 put(job/'batch.json',manifest)
 print('BATCH',sha(job/'batch.json'),len(tasks),grid,flush=True)
 ai.preview(job)
def render(job):
 from p70_report import report
 report(job)

