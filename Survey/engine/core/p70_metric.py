"""Estimate gravity and global scale after visual reconstruction, do not fabricate missing poses."""
from p70 import p,read,scale,put,np
from geometry6 import act,norm,unit
from scipy.spatial.transform import Rotation,Slerp
from scipy.interpolate import interp1d
from scipy.ndimage import uniform_filter1d
def run(out,path,names,srcs,cal):
 m=p.Reconstruction(path)
 pts={i:p.xyz for i,p in m.points3D.items() if p.error<1.5 and p.track.length()>=4}
 if len(pts)<100:raise ValueError('可用空间点过少')
 X=np.stack(list(pts.values()))
 ids={k:[] for k in names}
 for idx,v in m.images.items():
  if v.has_pose and v.name[:6] in ids:ids[v.name[:6]].append(v)
 cross=0
 for q in pts:
  if len({m.images[elem.image_id].name[:6] for elem in m.points3D[q].track.elements})>1:cross+=1
 if len(names)>1 and cross<30:raise ValueError('跨段几何支持不足')
 print('clean points / shared',len(pts),cross)
 data={}
 for k,src in zip(names,srcs):
  im=sorted(ids[k],key=lambda a:a.name)
  print(k,len(im))
  tm,ti,acc,gyro,tl,L=read(src)
  f=np.array([int(a.name.split('/')[-1][:-4]) for a in im]);C=np.array([a.projection_center() for a in im])
  Q=np.array([a.cam_from_world().rotation.matrix().T for a in im])
  t=tm[f]
  A=uniform_filter1d(acc,65,axis=0)
  g=unit(act(Q,(A[np.searchsorted(ti,t).clip(0,len(ti)-1)]-[-.103,-.265,.037])@cal['Ric']))
  beam=np.load(out/k/'spot.npz')
  import json
  veto_path=out/k/'glare.json'
  veto=np.array(json.loads(veto_path.read_bytes()).get('reject_times',[]) if veto_path.exists() else [],dtype=float)
  n=[]
  for h,a in enumerate(im):
   if len(veto) and np.min(abs(veto-t[h]))<=.075:continue
   z=np.searchsorted(tl,t[h]+.06)
   if z<2 or z>=len(L)-1:continue
   vals=L[z-2:z+2]
   if tl[z+1]-tl[z-2]>.30 or np.ptp(vals)>.17:continue
   d=np.median(vals)
   if d<.4 or d>9:continue
   x=np.array([pts[p.point3D_id] for p in a.points2D if p.point3D_id in pts])
   if len(x)<10:continue
   y=(x-C[h])@Q[h]
   b=beam['laser_p']+beam['laser_d']*d
   dist=norm(y[:,:2]/y[:,2,None]-b[:2]/b[2])*515
   ix=np.argsort(dist)[:12]
   ix=ix[dist[ix]<55]
   if len(ix)<4 or min(dist)>36:continue
   dep=y[ix,2]
   if np.std(dep)/np.mean(dep)>.13:continue
   n.append([f[h],t[h],d,np.median(dep),b[2]/np.median(dep),len(ix),np.min(dist),np.std(dep)/np.mean(dep)])
  if len(n)<6:raise ValueError('可验证的视觉深度样本不足，需要更多平移视角')
  n=np.array(n)
  data[k]=dict(n=n,t=t,f=f,Q=Q,C=C,g=g,tl=tl,D=L,beam=beam)
  print('ratio',k,len(n),np.percentile(n[:,4],[10,50,90]))
 g=np.vstack([r['g'] for r in data.values()])
 axis=unit(np.median(g,axis=0))
 R=Rotation.align_vectors([[0.,0.,1.]],axis[None])[0].as_matrix()
 n=np.vstack([r['n'] for r in data.values()])
 sc=scale(n)
 print('scale',sc)
 base=data[names[0]]['C'][0]
 Y=(X-base)@R.T*sc
 logs={'scale':sc,'shared':cross,'clean':len(X),'px':m.compute_mean_reprojection_error(),'features':len(m.points3D)}
 for k,r in data.items():
  t,Q,C,tl,L,g,beam,n=[r[x] for x in ['t','Q','C','tl','D','g','beam','n']]
  U=R@Q;P=(C-base)@R.T*sc
  test=n[:,1]%5<1.5
  if test.sum()<2 or (~test).sum()<4:raise ValueError('缺少分时检验样本')
  err=n[:,2]*(sc/n[:,4]-1)
  ga=np.degrees(np.arccos(np.clip(g@axis,-1,1)))
  z=tl-.06;j=np.searchsorted(t,z).clip(1,len(t)-1)
  speed=norm(P[j]-P[j-1])/(t[j]-t[j-1])
  ok=(z>=t.min())&(z<=t.max())&((t[j]-t[j-1])<.92)&(speed<2.)&(L>.35)&(L<10)&(np.r_[False,np.diff(tl)>.015])&(np.r_[np.diff(tl)<.16,False])
  for stamp in veto:ok &= abs(z-stamp)>.075
  z=z[ok];d=L[ok]
  B=Slerp(t,Rotation.from_matrix(U))(z).as_matrix()
  H=interp1d(t,P,axis=0)(z)
  Z=H+act(B,beam['laser_p']+beam['laser_d']*d[:,None])
  np.savetxt(out/(k+'_scale.csv'),np.c_[n,test,err],fmt='%.7g',delimiter=',',header='frame,t,d,depth,ratio,support,near_px,relstd,test,proxy_m')
  info=dict(frames=len(C),rays=len(Z),g50=np.median(ga),g95=np.percentile(ga,95),scale_train=np.median(n[~test,4]),train=int(sum(~test)),check=int(sum(test)),median_m=np.median(abs(err[test])),p90_m=np.percentile(abs(err[test]),90))
  print(k,info);logs[k]=info
  np.savez(out/(k+'.npz'),Q=U,C=P,X=Y,frame=r['f'],t=t,lt=z,L=Z,origin=H,ga=ga,scale=sc,check=n,test=test,err=err)
 put(out/'metrics.json',logs)
