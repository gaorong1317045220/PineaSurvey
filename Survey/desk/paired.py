"""One known, user-chosen SSH endpoint. No broadcast, no sensor controls, no cloud."""
import hashlib, ipaddress, json, os, re, shlex, shutil, subprocess, tempfile, threading, time
from pathlib import Path

import transfer as api

PATTERN=re.compile(r'rec_[0-9]{8}_[0-9]{6}')
FILES=tuple(api.FILES)+('quality63.json','coverage_p63.jsonl','vio64.jsonl','assistant68.json','outline68.json','commands68.jsonl')
REQUIRED=set(api.FILES)|{'quality63.json'}
REMOTE='/root/vio_capture/data/'
STATE='receiver.json'

class Busy(ValueError):pass
class Offline(ValueError):pass
class Stop(ValueError):pass

def addr(ip):
 host=ipaddress.IPv4Address(ip)
 if not any(host in ipaddress.IPv4Network(block) for block in ('192.168.0.0/16','10.0.0.0/8','172.16.0.0/12')):
  raise ValueError('请填写已配对松果 CAM 的局域网 IPv4 地址。')
 return str(host)

def host_env():
 # Standard OpenSSH known_hosts is required. Only existing key-based access is used.
 env=os.environ.copy()
 for k in ('SSH_ASKPASS','SSH_ASKPASS_REQUIRE'):env.pop(k,None)
 return env

QUERY=r"""
import sys,os,hashlib,json,re,socket,time
from pathlib import Path
root=Path('/root/vio_capture')
files=FILES_PLACEHOLDER
need=set(files[:5])
payload=dict(host=socket.gethostname(),cal=hashlib.sha256((root/'board_calib.json').read_bytes()).hexdigest())
def finish(status,**kw):
 payload.update(status=status,**kw)
 print(json.dumps(payload,separators=(',',':')))
 raise SystemExit()
def idle():
 if not Path('/maixapp/modelbest/run/busy').exists():
  return any(getname(p)=='launcher' for p in Path('/proc').glob('[0-9]*/comm'))
 for version in ('68','67'):
  try:
   data=json.loads(Path('/run/pinecam'+version+'.json').read_bytes())
   if not Path('/proc/'+str(int(data['pid']))).exists():continue
   if not 0<=time.time()-data['time']<=4:continue
   if data['state']!='idle' or data['active_l1'] is not False:return False
   return True
  except (KeyError,ValueError,TypeError,OSError):pass
 return False
def getname(p):
 try:return p.read_text().strip()
 except OSError:return ''
if payload['host']!=sys.argv[1] or payload['cal']!=sys.argv[2]:finish('identity')
if not idle():finish('busy')
if sys.argv[3]=='idle':finish('ok')
folder=root/'data'
def saved(path):
 if path.is_symlink() or not path.is_dir() or not re.fullmatch('rec_[0-9]{8}_[0-9]{6}',path.name):return False
 if not all((path/k).is_file() and not (path/k).is_symlink() and (path/k).stat().st_size>0 for k in need):return False
 try:
  status=json.loads((path/'quality63.json').read_bytes())['status']
  return not status.get('write_error') and status['saved'][0]>0
 except (OSError,KeyError,IndexError,ValueError,TypeError,AttributeError):return False
if sys.argv[3]=='list':
 rows={}
 for d in folder.iterdir():
  if saved(d):rows[d.name]=(d/'session.pvio').stat().st_size
 finish('ok',rows=rows)
d=folder/sys.argv[3]
if not saved(d):finish('unfinished')
sums={}
for f in files:
 p=d/f
 if not p.is_file() or p.is_symlink():continue
 h=hashlib.sha256()
 with p.open('rb') as fp:
  while True:
   chunk=fp.read(1024*1024)
   if not chunk:break
   h.update(chunk)
 sums[f]=[p.stat().st_size,h.hexdigest()]
if not idle():finish('busy')
finish('ok',manifest=sums)
""".replace('FILES_PLACEHOLDER',repr(FILES))

def checkstop(stop):
 if stop is not None and stop.is_set():raise Stop('自动接收已停止。')

def _sha(p,stop=None):
 h=hashlib.sha256()
 with p.open('rb') as fp:
  while True:
   checkstop(stop)
   data=fp.read(1024*1024)
   if not data:break
   h.update(data)
 return h.hexdigest()

class Client:
 def __init__(self,ip,stop=None):
  self.ip=addr(ip)
  self.host='root@'+self.ip
  self.env=host_env()
  self.stop=stop
  self.opts=['-o','StrictHostKeyChecking=yes','-o','ConnectTimeout=5','-o','ServerAliveInterval=7','-o','ServerAliveCountMax=2','-o','NumberOfPasswordPrompts=1']
  if 'SSH_ASKPASS' not in self.env:self.opts.extend(['-o','BatchMode=yes'])
  self.id=os.environ.get('PINEA_HOSTNAME','').strip()
  if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9._-]{0,62}',self.id):
   raise ValueError('请先配置已核对的设备主机名 PINEA_HOSTNAME，也可直接拖入本机录像。')
  self.cal=api.sha(api.CAL)
 def run(self,prog,args,timeout,monitor=False):
  checkstop(self.stop)
  exe=Path(os.environ['SystemRoot'])/'System32/OpenSSH'/(prog+'.exe')
  proc=subprocess.Popen([str(exe),*args],stdin=subprocess.DEVNULL,stdout=subprocess.PIPE,stderr=subprocess.PIPE,
      env=self.env,creationflags=subprocess.CREATE_NO_WINDOW)
  begin=last=time.monotonic()
  try:
   while True:
    checkstop(self.stop)
    try:stdout,_=proc.communicate(timeout=.4)
    except subprocess.TimeoutExpired:
     if time.monotonic()-begin>timeout:raise Offline('连接超时，稍后重试。')
     if monitor and time.monotonic()-last>10:
      self.query('idle')
      last=time.monotonic()
     continue
    break
  finally:
   if proc.poll() is None:
    proc.kill()
    proc.communicate()
  if proc.returncode:raise Offline('设备暂不可读，请检查地址与本机配对。')
  return stdout
 def query(self,key):
  if key not in ('idle','list') and not PATTERN.fullmatch(key):raise ValueError('录像编号异常。')
  command='python3 -B -c '+shlex.quote(QUERY)+' '+self.id+' '+self.cal+' '+key
  raw=self.run('ssh',[*self.opts,self.host,command],20 if key in ('list','idle') else 180)
  out=json.loads(raw)
  if not isinstance(out,dict) or out.get('host')!=self.id or out.get('cal')!=self.cal:raise ValueError('配对设备或标定不一致，未导入。')
  if out.get('status')=='busy':raise Busy('设备正忙或状态未更新，待空闲后再检查。')
  if out.get('status')!='ok':raise ValueError('录像尚未保存完成或写入异常。')
  return out
 def saved(self):
  records=self.query('list')['rows']
  if not isinstance(records,dict) or any(not PATTERN.fullmatch(k) or type(v)!=int or v<1 for k,v in records.items()):raise ValueError('设备清单异常。')
  return records
 def manifest(self,k):
  if not PATTERN.fullmatch(k):raise ValueError('无效编号。')
  hashes=self.query(k)['manifest']
  if not REQUIRED<=set(hashes)<=set(FILES):raise ValueError('录制文件不完整。')
  for size,sig in hashes.values():
   if type(size)!=int or size<0 or not re.fullmatch('[a-f0-9]{64}',sig):raise ValueError('录像校验数据异常。')
  return hashes
 def download(self,k,name,target):
  if not PATTERN.fullmatch(k) or name not in FILES:raise ValueError('无效文件。')
  self.run('scp',['-O','-q','-l','24576',*self.opts,self.host+':'+REMOTE+k+'/'+name,str(target)],3600,True)

def pull(client,k,send):
 if not PATTERN.fullmatch(k):raise ValueError('录像编号错误。')
 checkstop(client.stop)
 entries=client.manifest(k)
 base=api.ROOT/'inbox'
 base.mkdir(parents=True,exist_ok=True)
 target=base/k
 if target.exists():
  if all((target/f).is_file() and _sha(target/f,client.stop)==sig for f,(_,sig) in entries.items()):return target
  raise ValueError('同名录像的校验不同，已保留本机副本。')
 if shutil.disk_usage(base).free < sum(n for n,_ in entries.values())+256*1024*1024:raise ValueError('磁盘空间不足，请腾出空间再导入。')
 # Transfer to a private temporary subdirectory and publish via one rename.
 with tempfile.TemporaryDirectory(prefix='incoming72_',dir=base) as td:
  work=Path(td)/'raw';work.mkdir()
  for f,(size,sig) in entries.items():
   checkstop(client.stop)
   send('正在读取 '+k+'   '+f)
   client.download(k,f,work/f)
   if (work/f).stat().st_size!=size or _sha(work/f,client.stop)!=sig:raise ValueError('校验失败，未写入正式录像目录。')
  checkstop(client.stop)
  if client.manifest(k)!=entries:raise ValueError('传输时录像已变化，未导入。')
  checkstop(client.stop)
  work.rename(target)
 return target

def load():
 state=api.read(api.ROOT/STATE)
 try:
  if state['mode'] not in ('off','notice','auto') or not isinstance(state['seen'],list):return {}
  if not all(PATTERN.fullmatch(k) for k in state['seen']):return {}
  if state['cal']!=api.sha(api.CAL) or state['ip']!=addr(state['ip']):return {}
 except (ValueError,TypeError,KeyError,AttributeError):return {}
 return state

def save(state):
 path=api.ROOT/STATE
 tmp=path.with_suffix('.part')
 tmp.write_text(json.dumps(state,ensure_ascii=False,sort_keys=True),encoding='utf8')
 tmp.replace(path)

def catch_up(rows,ip,old,local):
 # A new pairing does not treat the entire device archive as new.
 rows=set(rows);known=rows&set(local)
 if old and old['ip']==ip:return sorted(rows-set(old['seen'])-known)
 if not known:return []
 return sorted(k for k in rows if k>max(known))

def baseline(rows,ip,mode,include=()):
 if mode not in ('auto','notice'):raise ValueError('选择接收方式。')
 if not set(include)<=set(rows):raise ValueError('未授权范围。')
 return dict(ip=addr(ip),mode=mode,seen=sorted(set(rows)-set(include)),cal=api.sha(api.CAL))

def pending(rows,state,local):
 return sorted(set(rows)-set(state['seen'])-set(local),reverse=True)

def cycle(state,local,stop,send,client=None):
 """At most one copy per background cycle. UI is responsible for checkpointing."""
 if not state or state['mode']=='off':return {},[],None
 client=client or Client(state['ip'],stop)
 rows=client.saved()
 todo=pending(rows,state,local)
 if state['mode']=='notice' or not todo:return rows,todo,None
 checkstop(stop)
 k=todo[0]
 send('正在校验 '+k)
 return rows,todo,pull(client,k,send)

