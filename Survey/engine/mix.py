"""Append only visually linked poses to an anchored reconstruction. No invented laser samples."""
from session import *
from geometry6 import act,unit
from scipy.ndimage import uniform_filter1d
from scipy.spatial.transform import Rotation
def pose(model,k,src,cal):
 ims=sorted([v for v in model.images.values() if v.has_pose and v.name.startswith(k+'/')],key=lambda x:x.name)
 if len(ims)<12:raise ValueError('可连续定位的视角不足')
 f=np.array([int(Path(a.name).stem)for a in ims],int)
 C=np.array([v.projection_center() for v in ims])
 Q=np.array([v.cam_from_world().rotation.matrix().T for v in ims])
 im=np.loadtxt(src/'cam0.csv',delimiter=',',ndmin=2)[:,0]
 raw=np.loadtxt(src/'imu0.csv',delimiter=',',ndmin=2)
 t=(im[f]-im[0])*1e-9-.0158;ti=(raw[:,0]-im[0])*1e-9
 a=uniform_filter1d(raw[:,5:8],65,axis=0)
 g=unit(act(Q,(a[np.searchsorted(ti,t).clip(0,len(ti)-1)]-[-.103,-.265,.037])@cal['Ric']))
 if not np.isfinite(g).all():raise ValueError('重力读数不稳定')
 return dict(frame=f,t=t,C=C,Q=Q,g=g)
def align(poses):
 g=np.vstack([a['g'] for a in poses.values()])
 axis=unit(np.median(g,axis=0))
 R=Rotation.align_vectors([[0.,0.,1.]],axis[None])[0].as_matrix()
 return R,axis
def shared(m,k,anchors):
 n=0;frames=set()
 for pt in m.points3D.values():
  if pt.error>=1.5 or pt.track.length()<4:continue
  views=[(e.image_id,m.images[e.image_id].name[:6]) for e in pt.track.elements]
  if any(key in anchors for _,key in views)and any(key==k for _,key in views):
   n+=1;frames.update(i for i,key in views if key==k)
 return n,len(frames)
def complete(job,path,inputs,cal,anchors):
 keys=inputs['sources']
 if len(anchors)==len(keys):return
 model=p.Reconstruction(path)
 base={k:pose(model,k,Path(keys[k]),cal)for k in anchors}
 R,axis=align(base)
 ref=base[anchors[0]]['C'][0]
 stats=get(job/'metrics.json')
 sc=stats['scale']
 with np.load(job/(anchors[0]+'.npz')) as z:
  X=z['X']
  if not np.allclose(z['C'],(base[anchors[0]]['C']-ref)@R.T*sc,atol=1.e-5):raise ValueError('锚定段坐标核验失败')
 for k in keys:
  if k in anchors:continue
  common,n=shared(model,k,anchors)
  if common<30 or n<5:raise ValueError('外接片段与定尺段共同特征不足，请在同一门框两侧留出重叠')
  info=pose(model,k,Path(keys[k]),cal)
  ga=np.degrees(np.arccos(np.clip(info['g']@axis,-1,1)))
  if np.median(ga)>6:raise ValueError('连接段的重力方向不一致，请分别查看')
  zero=np.empty((0,3))
  np.savez(job/(k+'.npz'),Q=R@info['Q'],C=(info['C']-ref)@R.T*sc,X=X,frame=info['frame'],t=info['t'],lt=np.zeros(0),L=zero,origin=zero,ga=ga,scale=sc,check=np.empty((0,8)),test=np.empty(0,dtype=bool),err=np.empty(0))
  stats[k]=dict(frames=len(ga),rays=0,g50=float(np.median(ga)),g95=float(np.percentile(ga,95)),shared=common,common_images=n,anchored_by=anchors)
 put(job/'metrics.json',stats)
def relative(job,path,inputs):
 cal=core.calibration(core.CAL)[0];m=p.Reconstruction(path)
 raw={k:pose(m,k,Path(s),cal) for k,s in inputs['sources'].items()}
 X=np.array([pt.xyz for pt in m.points3D.values() if pt.error<1.5 and pt.track.length()>=4])
 if len(X)<100:raise ValueError('清晰且可重复观测的空间点不足')
 R,axis=align(raw)
 if len(raw)>1:
  for k in raw:
   common,n=shared(m,k,set(raw)-{k})
   if common<30 or n<5:raise ValueError('共同特征不足，未把不同片段叠放在一起')
 for k,a in raw.items():
  if np.median(np.degrees(np.arccos(np.clip(a['g']@axis,-1,1))))>8:raise ValueError('竖直方向不可靠，只保留现场手记')
 return dict(X=X@R.T,tracks={k:dict(C=a['C']@R.T,frame=a['frame'],t=a['t'])for k,a in raw.items()},L=np.empty((0,3)))
