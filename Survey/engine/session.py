"""Read completed PVIO packets only. Measurement and explanatory views are kept separate."""
from pathlib import Path
import os,sys,hashlib,time,json,shutil,math
if not getattr(sys,'frozen',False):
 sys.path.insert(0,str(Path(__file__).parent.resolve()/'staging'))
import p70 as core
from p70 import np,cv2,p,put,get,pv,sha
import p70_split
def root():
 return Path(os.environ.get('PINEA_JOBS',str(Path.home()/'Documents/PineaSurvey'))).resolve()
def digest(s):return hashlib.sha256(s.encode('utf-8')).hexdigest()
def names_for(paths):
 if not 1<=len(paths)<=8:raise ValueError('一次可合并一至八段有重叠的录像')
 return ['s%05d'%i for i in range(len(paths))]
def source_key(srcs,online):
 return digest('pinea-survey-r7/'+str(bool(online))+'/'+core.identity(srcs))
def parse_lines(f):
 if f.is_file():
  with f.open('rb') as inp:
   for s in inp:
    if not s.strip() or len(s)>80000:continue
    try:row=json.loads(s)
    except ValueError:continue
    if isinstance(row,dict):yield row
def read_json(f):
 try:return get(f)
 except (ValueError,OSError):return {}
def sample_frames(d,t,detail=False):
 img=d/'input/images'; frames=d/'frames';frames.mkdir(exist_ok=True)
 step=min(30,max(12,round(len(t)/510)))
 prev=None
 for i in range(0,len(t)-step+1,step):
  best=(-1,None,None)
  for j in [i,i+step//4,i+step//2,i+3*step//4,i+step-1]:
   u=cv2.imdecode(np.fromfile(img/f'{j:06d}.jpg',np.uint8),0)
   v=cv2.Laplacian(u[40:-40,40:-40],cv2.CV_32F).var()
   if v>best[0]:best=(v,j,cv2.resize(u,(80,60),interpolation=cv2.INTER_AREA))
  _,j,u=best
  if prev is None or cv2.absdiff(u,prev).mean()>4:
   name=f'{j:06d}.jpg';shutil.copyfile(img/name,frames/name);prev=u
 return len(list(frames.glob('*.jpg')))
def visual(src,d,reason):
 d.mkdir(parents=True,exist_ok=True)
 a=pv.audit(src)
 if set(a['image_shapes'])!={'640x480x3'} or a['imu']['n']<10:raise ValueError('未找到完整的彩色影像或惯性记录')
 if any(a[t].get('backwards') for t in ['camera','imu','laser']) or a['camera'].get('equal'):raise ValueError('时间戳异常，原件已保留')
 img=d/'input/images';img.mkdir(parents=True,exist_ok=True)
 if not (d/'unpacked').exists():
  if any(img.iterdir()):img.rename(d/('partial_'+str(time.time_ns())));img.mkdir()
  core.unpack(src/'session.pvio',d/'input')
  (d/'unpacked').touch()
 a.update(metric=False,why=reason,selected=sample_frames(d,np.arange(a['camera']['n'])))
 put(d/'ready.json',a)
 return a
def prepare(src,d,cal):
 if (d/'ready.json').exists():
  a=get(d/'ready.json')
  if a['sha256']!=sha(src/'session.pvio'):raise ValueError('已有任务与当前原件校验不符')
  return a
 with (src/'laser0.csv').open('rb') as f:
  next(f,None);has30=sum(bool(s.strip())for _,s in zip(range(30),f))>=30
 if not has30:return visual(src,d,'未记录连续激光，保留现场记录和相对轮廓。')
 try:
  a=core.prepare(src,d,cal)
 except (ValueError,IndexError,UnboundLocalError) as exc:
  reasons={'weak spot support':'可确认的红色光斑太少','insufficient spread':'激光距离变化不足','too few temporal groups for calibration':'光斑分布的时间过短'}
  msg=reasons.get(str(exc),str(exc)[:50])
  if len(str(exc))>80 or not isinstance(exc,ValueError):msg='光斑校验未完成'
  return visual(src,d,msg+'，本段不标注尺寸。')
 a.update(metric=True)
 put(d/'ready.json',a);return a
def initialize(srcs,online):
 cv2.setNumThreads(1)
 srcs=sorted(Path(f).resolve() for f in srcs)
 names=names_for(srcs); key=source_key(srcs,online)
 job=root()/key[:20];job.mkdir(exist_ok=True,parents=True)
 print('JOB',job,flush=True)
 return job,dict(id=key,sources={k:str(src)for k,src in zip(names,srcs)},online=bool(online),calibration=sha(core.CAL))
def inputs(job,manifest):
 if (job/'input.json').is_file() and get(job/'input.json')!=manifest:raise ValueError('原件路径或任务信息已改变，请保留之前的录像并核对')
 put(job/'input.json',manifest)
 cal=core.calibration(core.CAL)[0]
 return {k:prepare(Path(src),job/k,cal)for k,src in manifest['sources'].items()}
def verify_source(man):
 if source_key([Path(p) for p in man['sources'].values()],man['online'])!=man['id']:raise ValueError('原件在读入过程中发生变化，请等保存结束再试')
def mapping(job,names):
 cal=core.calibration(core.CAL)[0]
 # A former capture on the same PC can contribute camera poses only if its
 # calibration AND every selected JPEG match by digest. No wall or dimension imported.
 if not (job/'registered.json').exists() and not os.environ.get('PINEA_FRESH'):
  inputs=get(job/'input.json')
  identity=core.identity([Path(v) for v in inputs['sources'].values()])
  prev=root().parent/'P7'/identity[:20]
  try:
   if (prev/'registered.json').is_file() and get(prev/'input.json')['id']==identity:
    path=(prev/get(prev/'registered.json')['path']).resolve()
    if path.is_relative_to(prev.resolve()) and path.exists():
     rec=p70_split.import_sparse(job,prev,path,{k:k for k in names})
     put(job/'registered.json',rec)
     print('全局重建  已按帧校验既有相机姿态',rec['counts'],flush=True)
  except (ValueError,OSError,RuntimeError,KeyError,TypeError):pass
 path=core.mapping(job,names,cal)
 if not path.resolve().is_relative_to(job.resolve()):raise ValueError('重建目录异常')
 return path
if __name__=='__main__':
 job,m=initialize(sys.argv[1:],True)
 with core.guard(job):
  a=inputs(job,m);verify_source(m)
  print([(k,v['selected'],v['metric'])for k,v in a.items()])
  print(mapping(job,list(a)))
