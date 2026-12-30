from session import *
import p70_room as pr,p70_edges as pe
def ray(t,pts,w,data,layout):
 d=data[t['k']];i=t['i'];cal=pr.calibration(pr.CAL)[0]
 T=pr.rot(layout['angle']);o=layout['center'];q=w['q']
 c=d['C'][i].copy();c[:2]=(c[:2]-o)@T
 rays=cv2.undistortPoints(np.array(pts,float).reshape(-1,1,2),cal['K'],cal['D'])[:,0]
 vals=np.c_[rays,np.ones(len(rays))]@d['Q'][i].T
 vals[:,:2]=vals[:,:2]@T
 return (c+vals*((w['z']-c[q])/vals[:,q,None]))[:,[1-q,2]]
def views(job,t,w,data,layout):
 cal=pr.calibration(pr.CAL)[0];K=cal['K'];T=pr.rot(layout['angle']);o=layout['center']
 q=w['q'];target=t['u'];xy=pr.point(w,target)@T.T+o
 views=[];seeds={(a['k'],a['i'])for a in t['views']}
 for k,d in data.items():
  c=d['C'].copy();c[:,:2]=(c[:,:2]-o)@T
  delta=xy-d['C'][:,:2];dist=pr.norm(delta)
  rays=np.einsum('nji,nj->ni',d['Q'],np.c_[delta,np.median(c[:,2])+.19-c[:,2]])
  uv=rays[:,:2]/np.maximum(.1,rays[:,2:])*K.diagonal()[:2]+K[:2,2]
  cosine=abs((pr.unit(delta)@T)[:,q])
  ok=(dist>1.15)&(dist<8.5)&(rays[:,2]>.75)&(uv[:,0]>45)&(uv[:,0]<595)&(uv[:,1]>5)&(uv[:,1]<475)&(cosine>.51)&(d['ga']<8)
  for i in np.flatnonzero(ok):
   score=pr.norm(uv[i]-[320,230])/270+.1*abs(dist[i]-3.2)+.7*(1-cosine[i])
   views.append((score-2*((k,i) in seeds),k,int(i),c[i]))
 selected=[];verticals=[];horiz=[]
 for _,k,i,c in sorted(views,key=lambda x:x[0]):
  if any(pr.norm(c-a[2])<.10 for a in selected):continue
  d=data[k];n=int(d['frame'][i]);file=job/k/'frames'/('%06d.jpg'%n)
  im=cv2.imdecode(np.fromfile(file,np.uint8),0)
  V,H=pe.view_lines(im,cal,d['Q'][i],c,T,w)
  selected.append((k,n,c));verticals.append(V);horiz.append(H)
  if len(selected)>=44:break
 return selected,verticals,horiz
def peaks(vs,tol=.045):
 rows=np.array([[u,a,b,j]for j,V in enumerate(vs)for u,a,b in V],float).reshape(-1,4);out=[]
 if len(rows)<4:return out
 for u in rows[:,0]:
  A=rows[abs(rows[:,0]-u)<=tol];u=np.median(A[:,0]);A=rows[abs(rows[:,0]-u)<=tol]
  n=len(np.unique(A[:,3]))
  if n<3:continue
  out.append((float(u),n,float(np.percentile(A[:,1],25)),float(np.percentile(A[:,2],75))))
 taken=[]
 for v in sorted(out,key=lambda z:-z[1]):
  if all(abs(q[0]-v[0])>tol*2 for q in taken):taken.append(v)
 return taken
if __name__=='__main__':
 cv2.setNumThreads(1);job=Path(sys.argv[1]);d=get(job/'evidence.json');layout=d['layout']
 data=pr.load(job)
 pairs={'A01':[[[242,48],[558,310],[269,251],[449,252]],[[260,17],[481,202]]],
 'A04':[[[152,226],[487,370],[239,268],[416,268]],[[293,94],[631,395],[374,130],[544,115]]],
 'A05':[[[163,0],[551,207]],[[209,58],[505,222]]],
 'A07':[[[157,136],[468,371]],[[253,90],[427,401]]],
 'A12':[[[249,214],[405,232],[251,82],[617,93]],[[244,247],[396,253],[238,59],[401,84]]]}
 for t in get(job/'batch.json')['tasks']:
  if t['id'] not in pairs:continue
  w=next(x for x in layout['walls']if x['id']==t['wall'])
  print(t['id'],round(t['u'],2),*(ray(v,pts,w,data,layout).round(2).tolist()for v,pts in zip(t['views'],pairs[t['id']])))
  loc,V,H=views(job,t,w,data,layout)
  for name,vs in [('V',V),('H',H)]:
   print(name,len(vs),' '.join('%d:%.2f/%.2f/%.2f'%(n,u,a,b)for u,n,a,b in peaks(vs)[:12]))

