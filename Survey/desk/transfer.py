"""Pinea Survey. Transfers only completed captures on the known LAN device. No sensor control."""
import sys, os, subprocess, threading, queue, re, ipaddress, urllib.request, json, hashlib, time, tempfile
from pathlib import Path
import csv
HERE=Path(__file__).resolve().parent
BASE=HERE.parent if not getattr(sys,'frozen',False) else Path(sys.executable).parent
PROJECT=BASE.parent
ROOT=Path(os.environ.get('PINEA_JOBS',str(Path.home()/'Documents'/'PineaSurvey')))
CAL=HERE/'p70_calibration.json' if getattr(sys,'frozen',False) else PROJECT/'p70_calibration.json'

PY=Path(sys.executable).with_name('python.exe')
FILES=['session.pvio','cam0.csv','imu0.csv','laser0.csv']
NAME=r'rec_\d{8}_\d{6}'
def sha(f):
 with f.open('rb') as fp:return hashlib.file_digest(fp,'sha256').hexdigest()
def complete(p):return all((p/f).is_file() for f in FILES)
def candidates():
 found={}
 for base in [ROOT/'inbox']:
  for d in base.glob('rec_*'):
   if (re.fullmatch(NAME,d.name) or (base==ROOT/'inbox' and re.fullmatch(r'local_[0-9a-f]{16}',d.name))) and complete(d):found[d.name]=d.resolve()
 return found
def pull(ip,name,send):
 import paired
 return paired.pull(paired.Client(ip),name,send)
def reports():
 return sorted((p for p in ROOT.glob('*/survey.html') if re.fullmatch('[a-f0-9]{20}',p.parent.name)),key=lambda p:p.stat().st_mtime_ns,reverse=True)

def read(p,default=None):
 try:return json.loads(p.read_bytes())
 except (ValueError,OSError):return {} if default is None else default

def inspect_take(path):
 """Fast local checks. Never treat a successful transfer as geometric validation."""
 st=read(path/'quality63.json').get('status',{})
 if not complete(path):return '文件不全','',False
 if st.get('write_error'):return '写入异常','',False
 counts=st.get('saved',[])
 if len(counts)>=3:
  n,imu,laser=counts[:3]
  hz=(st.get('camera_timing') or {}).get('hz') or 30
  length=int(round(n/hz))
  tm=f'{length//60:02d}:{length%60:02d}'
  if not laser:return '无激光',tm,False
  if n<144 or laser<30 or imu<10:return '数据不足',tm,False
  return ('有丢帧' if st.get('dropped') else '三路已存'),tm,True
 for file,count in (('laser0.csv',30),('imu0.csv',10),('cam0.csv',144)):
  with (path/file).open('rb') as f:
   first=f.readline()
   if not first.startswith((b'#timestamp_ns',b'\xef\xbb\xbf#timestamp_ns')):return '格式待查','',False
   for _ in range(count):
    if not f.readline():return ('无激光' if file=='laser0.csv' and _==0 else '数据不足'),'',False
  if file=='cam0.csv':
   with (path/file).open('r',encoding='utf-8-sig') as f:
    next(f)
    if f.readline().split(',')[2:4]!=['640','480']:return '分辨率不符','',False
 return '待校验','',True

def engine_command():
 if getattr(sys,'frozen',False):
  f=BASE/'PineaEngine'/'PineaEngine.exe'
  if not f.is_file():raise ValueError('处理引擎缺失，请将 PineaEngine 和工作台放回同一安装目录。')
  return [str(f)]
 return [str(PY),'-B','-u',str(BASE/'engine'/'cli.py')]

def engine(args,notify):
 env=os.environ.copy();env.update(PYTHONIOENCODING='utf-8',PYTHONUNBUFFERED='1',PINEA_JOBS=str(ROOT))
 env['PYINSTALLER_RESET_ENVIRONMENT']='1'
 ROOT.mkdir(parents=True,exist_ok=True)
 logdir=ROOT/'logs';logdir.mkdir(exist_ok=True)
 log=logdir/('run_'+time.strftime('%Y%m%d_%H%M%S')+'_'+str(time.time_ns()%100000)+'.log')
 job=None;err='引擎未能完成，请查看处理记录。'
 stages=[('JOB ',0,'核对录像与文件完整性'),('光斑与画面校验',1,'校验画面和激光光斑'),('提取特征',2,'提取视觉特征'),('匹配',2,'匹配重叠视角'),('全局重建',3,'重建相机轨迹'),('clean points',3,'校正重力与尺度'),('检测候选',4,'提取墙线和门窗候选'),('BATCH ',4,'生成复核拼图'),('MAP ',5,'面壁智能正在复核'),('REPORT ',6,'整理现场记录与空间复核'),('RESULT ',6,'报告已生成')]
 with log.open('w',encoding='utf8') as fp:
  p=subprocess.Popen([*engine_command(),*args],stdout=subprocess.PIPE,stderr=subprocess.STDOUT,stdin=subprocess.DEVNULL,encoding='utf8',errors='replace',env=env,creationflags=subprocess.CREATE_NO_WINDOW,cwd=ROOT)
  for line in p.stdout:
   s=line.strip()
   fp.write(line);fp.flush()
   if s.startswith('RESULT '):job=Path(s[7:]).parent
   if s.startswith('ERROR '):
    err=s[6:][:230]
    for key,txt in [('insufficient spread','光斑距离变化太小，请补拍远近不同的实体表面。'),('weak spot support','可识别的光斑太少，建议补拍光斑清晰的实体表面。'),('too few temporal groups','可校验的光斑时段不足，请连续采集一段。')]:
     if key in err:err=txt
   if 'Error: ' in s:err=s.split('Error: ',1)[1][:230]
   for pattern,idx,title in stages:
    if pattern in s:
     notify(idx,title+(' · '+s[4:] if s.startswith('MAP ') else ''));break
  if p.wait()!=0 or not job or not (job/'survey.html').is_file() or job.parent.resolve()!=ROOT.resolve() or not re.fullmatch('[0-9a-f]{20}',job.name):
   raise ValueError(err+'\n\n处理记录保存在 '+str(log))
 return job

def preview_file(src):
 """Read a single early camera packet. No frame exported or retained on disk."""
 import struct
 header=struct.Struct('<4sB3xqI')
 with (src/'session.pvio').open('rb') as fp:
  for i in range(360):
   raw=fp.read(header.size)
   if len(raw)!=header.size:break
   magic,kind,ts,n=header.unpack(raw)
   if magic!=b'PVIO' or not 0<n<=4*1024**2:break
   if kind==5:
    data=fp.read(n)
    if len(data)==n and data[:4]==struct.pack('<HH',640,480):return data[16:]
    break
   fp.seek(n,1)
 return b''


FIELD_FILES=('assistant68.json','outline68.json','commands68.jsonl')
def has_field(path):
 return any((path/f).is_file() for f in FIELD_FILES)

def local_take(src,send):
 """Import a Pinea take from removable media, without copying arbitrary user files."""
 import paired,shutil
 src=Path(src).resolve()
 if not complete(src):raise ValueError('录像原件不全。')
 base=ROOT/'inbox';base.mkdir(parents=True,exist_ok=True)
 if src.parent==base.resolve():return src
 def inventory():
  files={}
  for f in paired.FILES:
   p=src/f
   if p.is_symlink():raise ValueError('导入目录包含文件链接，请选择原始文件夹。')
   if p.is_file():
    st=p.stat();files[f]=(st.st_size,st.st_mtime_ns)
  return files
 stamps=inventory()
 send(0,'核对原件与现场助手记录')
 key=src.name if paired.PATTERN.fullmatch(src.name) else 'local_'+sha(src/'session.pvio')[:16]
 dest=base/key
 if dest.is_symlink() or (dest.exists() and not complete(dest)):raise ValueError('同名目录不完整，请先核对本机文件。')
 add=[];exists=dest.exists()
 for f in stamps:
  q=dest/f
  if q.is_symlink() or (q.exists() and (not q.is_file() or sha(q)!=sha(src/f))):
   raise ValueError('同名录像的 '+f+' 不一致，已保留本机原件。')
  if not q.exists():add.append(f)
 if shutil.disk_usage(base).free<sum(stamps[f][0] for f in add)+64*1024*1024:raise ValueError('可用空间不足，请释放空间后再导入。')
 with tempfile.TemporaryDirectory(prefix='local72_',dir=base) as tmp:
  stage=Path(tmp)/'raw';stage.mkdir()
  for f in add:
   send(0,'正在复制与校验  '+f)
   shutil.copyfile(src/f,stage/f)
   if sha(src/f)!=sha(stage/f):raise ValueError('校验不一致，请检查源文件。')
  if stamps!=inventory():raise ValueError('原件仍在变化，请在保存完成后重试。')
  if not exists:stage.rename(dest)
  else:
   for f in add:
    if (dest/f).exists():raise ValueError('本机目录已更新，请重新核对。')
    (stage/f).rename(dest/f)
 return dest
