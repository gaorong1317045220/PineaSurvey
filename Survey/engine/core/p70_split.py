"""Separate temporal matching within a take, visual retrieval between takes."""
from p70 import Path,sha,p,np,put,get,time,calibration,CAL
import sqlite3
def check(metrics,names):
 scores=[metrics[k]['scale_train'] for k in names]
 gap=max(scores)/min(scores)-1
 if gap>.10:return '各段独立定尺相差 %.1f%%，超过 10%%'%(100*gap)
 if any(metrics[k]['median_m']>.35 for k in names):return '分时检查的激光与邻域深度中位差超过 35 厘米'
 if any(metrics[k]['g50']>6 for k in names):return '重力方向不稳定'
 return ''
def import_sparse(job,root,path,sources):
 # Explicit local cache migration. Never read a floorplan, room coordinates or dimensions.
 model=p.Reconstruction(path)
 cal=calibration(CAL)[0];K=cal['K']
 for cam in model.cameras.values():
  if (cam.width,cam.height)!=(640,480) or cam.model.name!='OPENCV' or not np.allclose(cam.params,np.r_[K[0,0],K[1,1],K[0,2],K[1,2],cal['D']],rtol=1e-10,atol=1e-12):raise ValueError('相机不匹配')
 hashes={};counts={}
 for old,k in sources.items():
  a,b=[{p.name:sha(p) for p in d.glob('*.jpg')} for d in (root/old/'frames',job/k/'frames')]
  if not a or a!=b:raise ValueError('关键帧不匹配')
  hashes[k]=a;counts[k]=0
 for im in model.images.values():
  old,sub,name=im.name.split('/')
  k=sources[old]
  if sub!='frames' or name not in hashes[k]:raise ValueError('模型引用了其他数据')
  im.name=k+'/frames/'+name
  counts[k]+=int(im.has_pose)
 if min(counts.values())<12:raise ValueError('缓存模型视角不足')
 folder=job/'verified_sparse';folder.mkdir(exist_ok=True)
 model.write(folder)
 put(folder/'origin.json',dict(source=str(path.resolve()),files=hashes,counts=counts,calibration=sha(CAL)))
 return dict(path=folder.name,counts=counts,source='verified_sparse')
def split_db(job,names,ro,fe):
 import p70_match
 work=job/'split';work.mkdir(exist_ok=True)
 merged=work/'merged.db'
 if (work/'done').exists():return merged
 databases=[]
 for k in names:
  d=work/k;d.mkdir(exist_ok=True);db=d/'part.db'
  if not (d/'ready').exists():
   if db.exists():db.rename(d/f'partial{time.time_ns()}.db')
   print('段内匹配',k,flush=True)
   p.extract_features(db,job/k/'frames',camera_mode=p.CameraMode.SINGLE,reader_options=ro,extraction_options=fe,device=p.Device.cpu)
   p.match_sequential(db,matching_options=p.FeatureMatchingOptions(num_threads=6),pairing_options=p.SequentialPairingOptions(overlap=6,quadratic_overlap=True),device=p.Device.cpu)
   p70_match.retrieve(db,d,'within')
   with sqlite3.connect(db) as con:con.execute('UPDATE images SET name=?||name',(k+'/frames/',))
   (d/'ready').touch()
  databases.append(db)
 cur=databases[0]
 for i,nxt in enumerate(databases[1:],1):
  tmp=work/('merge%d_%d.db'%(i,time.time_ns()))
  with p.Database.open(cur) as a,p.Database.open(nxt) as b,p.Database.open(tmp) as c:p.Database.merge(a,b,c)
  cur=tmp
 print('跨段回环匹配',flush=True)
 p70_match.retrieve(cur,work,'between')
 with sqlite3.connect(cur) as src,sqlite3.connect(merged) as dst:src.backup(dst)
 (work/'done').touch()
 return merged


def consistency(job):
 # Distinguish sensitivity across solvers from a comparison against external ground truth.
 result={'warnings':[],'delta':{}}
 m=get(job/'metrics.json');src=get(job/'input.json');names=list(src['sources'])
 scales=[m[k]['scale_train'] for k in names if 'scale_train' in m[k]]
 result['gap']=max(scales)/min(scales)-1
 if result['gap']>.03:result['warnings'].append('各段定尺差异超过 3%，请复测主要跨度。')
 other=job.parent/'offline_check'/job.name
 if not (other/'layout.json').exists() or get(other/'input.json')['id']!=src['id']:return result
 g,h=[get(d/'layout.json')['grid'] for d in [job,other]]
 if [len(u) for u in g]!=[len(u) for u in h]:
  result['warnings'].append('相同录像独立重建后分区数量不一致，不能采用本次分区。')
  return result
 n=get(other/'metrics.json')
 result['repeat_frames']=sum(n[k]['frames'] for k in names)
 r=[n[k]['scale_train'] for k in names];result['repeat_gap']=max(r)/min(r)-1
 for axis,a,b in zip('XY',g,h):
  for i,(x,y) in enumerate(zip(np.diff(a),np.diff(b)),1):
   result['delta'][axis+str(i)]=dict(first=float(x),repeat=float(y),delta=float(abs(x-y)))
 if any(v['delta']>.05 for v in result['delta'].values()):
  result['warnings'].append('同一批录像两次重建有跨度相差超过 5 厘米，尺寸暂不采信。')
 return result

