"""MAP proposes an object. Fit a frame by re-observing its edges in raw views."""
import cv2,numpy as np
from p70_room import calibration,CAL,point,rot,norm,unit
from scipy.spatial.distance import pdist

def kind(v):
 k=v['opening']
 if (k in ('door','window') and v['left']==v['right']==k and
     v['same']=='yes' and v['surface'] in (k,'glass') and v['risk']=='clear'):return k

def view_lines(im,cal,Q,C,T,w):
 q=w['q']
 lines=cv2.createLineSegmentDetector().detect(im)[0]
 if lines is None:return np.empty((0,3)),np.empty((0,3))
 pairs=lines.reshape(-1,2,2).astype(float)
 pairs=pairs[norm(pairs[:,1]-pairs[:,0])>35]
 if not len(pairs):return np.empty((0,3)),np.empty((0,3))
 ray=cv2.undistortPoints(pairs.reshape(-1,1,2),cal['K'],cal['D'])[:,0]
 a=np.c_[ray,np.ones(len(ray))]@Q.T
 a[:,:2]=a[:,:2]@T
 a=a.reshape(-1,2,3)
 a=a[np.min(abs(a[:,:,q]),axis=1)>.25]
 depth=(w['z']-C[q])/a[:,:,q]
 uv=(C+a*depth[:,:,None])[:,:,[1-q,2]]
 uv=uv[(depth.min(axis=1)>1)&(depth.max(axis=1)<10)]
 dx,dy=abs(uv[:,1]-uv[:,0]).T
 u,v=uv.mean(axis=1).T
 vlines=(dy>.29)&(dx<.025+.043*dy)&(u>w['lo']-.06)&(u<w['hi']+.06)
 hlines=(dx>.34)&(dy<.025+.05*dx)
 return np.c_[u,v-dy/2,v+dy/2][vlines],np.c_[v,u-dx/2,u+dx/2][hlines]

def fit(job,data,w,t,v,layout):
 typ=kind(v)
 if not typ:return
 cal=calibration(CAL)[0];K=cal['K'];T=rot(layout['angle']);o=layout['center']
 q=w['q'];target=t['u'];xy=point(w,target)@T.T+o
 views=[];seeds={(a['k'],a['i']) for a in t['views']}
 for k,d in data.items():
  c=d['C'].copy();c[:,:2]=(c[:,:2]-o)@T
  delta=xy-d['C'][:,:2];dist=norm(delta)
  rays=np.einsum('nji,nj->ni',d['Q'],np.c_[delta,np.median(c[:,2])+.24-c[:,2]])
  uv=rays[:,:2]/np.maximum(.1,rays[:,2:])*K.diagonal()[:2]+K[:2,2]
  cosine=abs((unit(delta)@T)[:,q])
  ok=(dist>1.55)&(dist<7.5)&(rays[:,2]>1)&(uv[:,0]>75)&(uv[:,0]<565)&(uv[:,1]>10)&(uv[:,1]<470)&(cosine>.5)&(d['ga']<7)
  for i in np.flatnonzero(ok):
   score=norm(uv[i]-[320,230])/270+.15*abs(dist[i]-3.2)+.55*(1-cosine[i])
   views.append((score-2*((k,i) in seeds),k,int(i),c[i]))
 selected=[];obs=[];verticals=[]
 for _,k,i,c in sorted(views,key=lambda x:x[0]):
  if any(norm(c-a[2])<.09 for a in selected):continue
  d=data[k];n=int(d['frame'][i]);file=job/k/'frames'/('%06d.jpg'%n)
  im=cv2.imdecode(np.fromfile(file,np.uint8),0)
  V,H=view_lines(im,cal,d['Q'][i],c,T,w)
  selected.append((k,n,c));verticals.append(V)
  if len(V) and len(H):
   for h,a,b in H:
    if not .4<b-a<3.8 or not a-.12<target<b+.12:continue
    # Header or sill must touch two independently detected jambs.
    U=V[(V[:,1]<h+.16)&(V[:,2]>h-.16)]
    for x,y,z in U[abs(U[:,0]-a)<.16]:
     for r,s,f in U[abs(U[:,0]-b)<.16]:
      if min(z,f)-max(y,s)<.25 or not x+.05<target<r-.05:continue
      if not (.55 if typ=='door' else .45)<r-x<(2.65 if typ=='door' else 3.7):continue
      if typ=='door' and (h<c[2]+.18 or min(h-s,h-y)<.4):continue
      obs.append((x,r,h,len(selected)-1,min(z-y,f-s)))
  if len(selected)>=32:break
 if not obs:return
 obs=np.array(obs);best=None
 for x,r,h,_,_ in obs:
  dist=np.abs(obs[:,:3]-[x,r,h])
  use=np.flatnonzero((dist[:,0]<.08)&(dist[:,1]<.08)&(dist[:,2]<.11))
  by_view={}
  for j in sorted(use,key=lambda j:dist[j].sum()):by_view.setdefault(int(obs[j,3]),j)
  if len(by_view)<2:continue
  hit=obs[list(by_view.values())]
  a,b,level=np.median(hit[:,:3],axis=0)
  extra={}
  for j,V in enumerate(verticals):
   if j in by_view:continue
   # Allow a partial lintel when both long jambs are independently present.
   U=V[(V[:,1]<level+.12)&(V[:,2]>level-.12)&(V[:,2]-V[:,1]>.45)]
   if typ=='door':U=U[U[:,1]<level-.38]
   if len(U)<2:continue
   A,B=U[np.argmin(abs(U[:,0,None]-[a,b]),axis=0)]
   if max(abs(A[0]-a),abs(B[0]-b))<.06 and min(A[2],B[2])-max(A[1],B[1])>.34:extra[j]=[A[0],B[0]]
  if len(by_view)<3 and len(extra)<2:continue
  loc=[selected[j][2] for j in [*by_view,*extra]]
  baseline=float(max(pdist(loc)))
  if baseline<.35:continue
  allpairs=np.vstack([hit[:,:2],np.array(list(extra.values())).reshape(-1,2)])
  a,b=np.median(allpairs,axis=0)
  spread=float(np.ptp(allpairs,axis=0).max())
  if spread>.14 or np.max(hit[:,4])<.6:continue
  score=len(hit)+.35*len(extra)+min(1,baseline)+np.median(hit[:,4])-abs((a+b)/2-target)
  if not best or best[0]<score:
   best=(score,dict(kind=typ,a=a,b=b,spread=spread,task=t['id'],method='multiview',level=level,baseline=baseline,views=[selected[j][:2] for j in [*by_view,*extra]],full=len(by_view),searched=len(selected)))
 return best[1] if best else None

def overlays(job,data,w,e,layout):
 """Browser overlay in the original frame coordinates. Raw photos are unmodified."""
 import html
 cal=calibration(CAL)[0];T=rot(layout['angle'])
 top=e['level'];h=-.65 if e['kind']=='door' else .48
 V=np.array([np.r_[point(w,u)@T.T+layout['center'],z] for u,z in
   [(e['a'],top+h),(e['a'],top),(e['b'],top),(e['b'],top+h)]])
 frames=[]
 for k,n in e['views'][:e['full']][:2]:
  d=data[k];i=int(np.where(d['frame']==n)[0][0])
  xyz=(V-d['C'][i])@d['Q'][i]
  if min(xyz[:,2])<.2:continue
  uv=cv2.projectPoints(xyz,np.zeros(3),np.zeros(3),cal['K'],cal['D'])[0][:,0]
  line=' '.join('%.1f,%.1f'%tuple(q) for q in uv)
  file=f'{k}/frames/{n:06d}.jpg'
  frames.append(f'<div><svg viewBox="0 0 640 480" width="100%"><image width="640" height="480" href="{file}"/><polyline points="{line}" fill="none" stroke="black" stroke-width="4"/><polyline points="{line}" fill="none" stroke="#48ffcb" stroke-width="2"/></svg><a href="{file}">原图 · 录像 {int(k[1:])+1} / 帧 {n}</a></div>')
 return ''.join(frames)
