"""P7 offline recorder import. Work only on the PC, never trust board pose continuity."""
import os,sys,json,hashlib,shutil,time,contextlib,argparse
from pathlib import Path
for var in ('OPENBLAS_NUM_THREADS','MKL_NUM_THREADS','OMP_NUM_THREADS'):os.environ[var]='1'
import numpy as np, cv2,pycolmap as p
import pvio_check as pv
from ingest import sha,calibration,unpack
from spot6 import fit
HERE=Path(__file__).resolve().parent
HOME=Path(os.environ.get('PINEA_JOBS', str(Path.home()/'Documents'/'PineaSurvey')))
CAL=HERE/'p70_calibration.json'
required=['session.pvio','imu0.csv','cam0.csv','laser0.csv']
optional=['coverage_p63.jsonl','vio64.jsonl','quality63.json']
def put(path,v):
 t=path.with_suffix('.tmp')
 t.write_text(json.dumps(v,ensure_ascii=False,indent=2,allow_nan=False,default=lambda x:x.tolist()),encoding='utf8')
 t.replace(path)
def get(path):return json.loads(path.read_bytes())
def identity(paths):
 hashes=set();out=[]
 for src in sorted(paths):
  files={f:sha(src/f) for f in required+optional if f in required or (src/f).is_file()}
  if files['session.pvio'] in hashes:raise ValueError('不要重复选择同一段录像')
  hashes.add(files['session.pvio']);out.append(files)
 if not out:raise ValueError('请添加录像')
 return hashlib.sha256(json.dumps([sha(CAL),out],sort_keys=True).encode()).hexdigest()
def scale(n):
 if len(n)<12:raise ValueError('可用光斑附近的深度不足，请补拍不同距离的哑光实体面')
 v=n[n[:,1]%5>=1.5,4]
 if len(v)<8 or not np.all(np.isfinite(v)) or np.median(v)<=0:raise ValueError('激光定尺样本不足')
 return np.median(v)
def read(src):
 t=np.loadtxt(src/'cam0.csv',delimiter=',',ndmin=2)[:,0]
 i=np.loadtxt(src/'imu0.csv',delimiter=',',ndmin=2)
 l=np.loadtxt(src/'laser0.csv',delimiter=',',ndmin=2)
 l=l[l[:,4]!=2]
 return (t-t[0])*1e-9-.0158,(i[:,0]-t[0])*1e-9,i[:,5:8],i[:,2:5],(l[:,0]-t[0])*1e-9,l[:,2]/1000
def prepare(src,dest,cal):
 dest.mkdir(exist_ok=True)
 if (dest/'ready.json').exists():return get(dest/'ready.json')
 a=pv.audit(src)
 if set(a['image_shapes'])!={'640x480x3'} or a['imu']['n']<10 or a['laser']['n']<30:raise ValueError(src.name+' 需要 640×480 彩色、IMU、连续激光三路数据')
 if any(a[t]['backwards'] for t in ['camera','imu','laser']) or a['camera']['equal']:raise ValueError('时间戳倒退或重复曝光索引')
 t,ti,acc,g,tl,L=read(src)
 img=dest/'input/images';img.mkdir(parents=True,exist_ok=True)
 if not (dest/'unpacked').exists():
  if any(img.iterdir()):img.rename(dest/('incomplete_'+str(time.time_ns())));img.mkdir()
  unpack(src/'session.pvio',dest/'input');(dest/'unpacked').touch()
 np.savez(dest/'input/raw.npz',**cal,t=t+.0158,tl=tl,dist=L)
 print('光斑与画面校验',src.name,len(t),flush=True)
 fit(dest)
 z=np.load(dest/'spot.npz')
 if np.linalg.norm(z['laser_p'][:2])<.009 or np.ptp(np.percentile(z['range_m'],[10,90]))<.2:raise ValueError('光斑集中在同一距离或外参退化，需补拍远近不同的实体面')
 frames=dest/'frames';frames.mkdir(exist_ok=True)
 step=min(30,max(12,round(len(t)/510)))
 prev=None
 for i in range(0,len(t)-step+1,step):
  candidates=[]
  for j in [i,i+step//4,i+step//2,i+3*step//4,i+step-1]:
   path=img/f'{j:06d}.jpg'
   u=cv2.imdecode(np.fromfile(path,np.uint8),0)
   candidates.append((cv2.Laplacian(u[40:-40,40:-40],cv2.CV_32F).var(),j,cv2.resize(u,(80,60),interpolation=cv2.INTER_AREA)))
  _,j,u=max(candidates,key=lambda v:v[0])
  if prev is None or cv2.absdiff(u,prev).mean()>4:
   name=f'{j:06d}.jpg';shutil.copyfile(img/name,frames/name);prev=u
 a['selected']=len(list(frames.glob('*.jpg')))
 if a['selected']<12:raise ValueError('有效视角不足，请边走边拍，保留前后重叠')
 if (src/'coverage_p63.jsonl').exists():
  a['board_reviews']=[x for x in (json.loads(s) for s in (src/'coverage_p63.jsonl').read_bytes().splitlines() if s.strip()) if x.get('event')=='map_response']
  seq=np.loadtxt(src/'cam0.csv',delimiter=',',ndmin=2)[:,1]
  for v in a['board_reviews']:
   j=np.where(seq==v.get('seq'))[0];v['index']=int(j[0]) if len(j)==1 else None
 put(dest/'ready.json',a)
 return a
def mapping(job,names,cal):
 import p70_match
 p.logging.minloglevel=2
 if (job/'registered.json').exists():return job/get(job/'registered.json')['path']
 db=job/'scene.db'
 K=cal['K'];pars=np.r_[K[0,0],K[1,1],K[0,2],K[1,2],cal['D']]
 ro=p.ImageReaderOptions(camera_model='OPENCV',camera_params=','.join(map(str,pars)))
 fe=p.FeatureExtractionOptions(num_threads=6);fe.sift.max_num_features=2200
 if len(names)>1:
  from p70_split import split_db
  db=split_db(job,names,ro,fe)
 else:
  if not (job/'features').exists():
   if db.exists():db.rename(job/f'partial{time.time_ns()}.db')
   files=sorted(f.relative_to(job).as_posix() for k in names for f in (job/k/'frames').glob('*.jpg'))
   print('提取特征',len(files),flush=True)
   p.extract_features(db,job,image_names=files,camera_mode=p.CameraMode.SINGLE,reader_options=ro,extraction_options=fe,device=p.Device.cpu)
   (job/'features').touch()
  if not (job/'matched').exists():
   print('相邻视角匹配',flush=True)
   p.match_sequential(db,matching_options=p.FeatureMatchingOptions(num_threads=6),pairing_options=p.SequentialPairingOptions(overlap=6,quadratic_overlap=True),device=p.Device.cpu)
   p70_match.retrieve(db,job)
   (job/'matched').touch()
 print('全局重建与回环优化',flush=True)
 opt=p.GlobalPipelineOptions(num_threads=6,min_model_size=12,random_seed=42)
 ba=opt.mapper.bundle_adjustment;ba.refine_focal_length=False;ba.refine_extra_params=False
 folder=job/('sfm_'+str(time.time_ns()));folder.mkdir()
 models=p.global_mapping(db,job,folder,options=opt)
 if not models:raise ValueError('未找到连续场景，请补拍有视差、前后重叠的画面')
 idx=max(models,key=lambda i:models[i].num_reg_images())
 m=models[idx];print(m.summary(),flush=True)
 count={k:sum(a.name.startswith(k+'/') for a in m.images.values() if a.has_pose) for k in names}
 if min(count.values())<12:raise ValueError('有录像不能可靠接入主模型，请单独处理或补拍连接区域')
 path=folder/str(idx)
 put(job/'registered.json',dict(path=path.relative_to(job).as_posix(),counts=count,components=[s.num_reg_images() for s in models.values()]))
 return path
@contextlib.contextmanager
def guard(job):
 import msvcrt
 with (job/'process.lock').open('a+b') as f:
  f.seek(0)
  try:msvcrt.locking(f.fileno(),msvcrt.LK_NBLCK,1)
  except OSError:raise ValueError('本任务已在运行')
  try:yield
  finally:f.seek(0);msvcrt.locking(f.fileno(),msvcrt.LK_UNLCK,1)
def begin(srcs):
 cv2.setNumThreads(1)
 srcs=sorted(Path(x).resolve() for x in srcs)
 key=identity(srcs);job=HOME/key[:20];job.mkdir(exist_ok=True,parents=True)
 names=[f's{i:05d}' for i in range(len(srcs))]
 print('JOB',job,flush=True)
 with guard(job):
  cal,_=calibration(CAL)
  put(job/'input.json',dict(id=key,sources=dict(zip(names,map(str,srcs))),calibration=sha(CAL)))
  for src,k in zip(srcs,names):prepare(src,job/k,cal)
  if key!=identity(srcs):raise ValueError('录像在读取过程中改变，请等保存完毕')
  path=mapping(job,names,cal)
  import p70_metric
  if not (job/'metrics.json').exists():p70_metric.run(job,path,names,srcs,cal)
  print('检测候选边界并准备面壁复核',flush=True)
  import p70_room
  from p70_split import check
  reason=check(get(job/'metrics.json'),names)
  if reason:raise ValueError(reason+'。已暂停出图，请单段处理或补拍两段都有的实体边界。')
  if (job/'batch.json').exists():
   import p70_ai
   p70_ai.preview(job)
  else:p70_room.prepare(job)
 return job
if __name__=='__main__':
 a=argparse.ArgumentParser();a.add_argument('sources',nargs='*');a.add_argument('--resume',type=Path);a.add_argument('--send-reviewed');a.add_argument('--local',action='store_true')
 args=a.parse_args()
 job=args.resume or begin(args.sources)
 with guard(job):
  import p70_room,p70_ai
  if args.send_reviewed:p70_ai.send(job,args.send_reviewed)
  p70_room.render(job)
  print('RESULT',job/'index.html',flush=True)

