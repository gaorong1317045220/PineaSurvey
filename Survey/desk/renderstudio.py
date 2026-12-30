"""Optional Cycles rendering for the exact plan inside the selected project.
No user script or converted mesh will be loaded. Only bundled script plus data.
"""
from pathlib import Path
import os,json,hashlib,sys,subprocess,shutil
import transfer as api
HERE=Path(__file__).resolve().parent
FROZEN=getattr(sys,'frozen',False)
ENGINE=HERE if FROZEN else HERE.parent/'engine'
SCRIPT=(HERE if FROZEN else HERE.parent/'design')/'interior.py'
if not FROZEN:sys.path.insert(0,str(ENGINE))
import sceneio
def blender():
 candidates=[Path(os.environ.get('ProgramFiles','C:/Program Files'))/'Blender Foundation']
 for d in candidates:
  for part in ('Blender 5.2','Blender 5.3','Blender 5.1','Blender 5.0','Blender 4.5'):
   f=d/part/'blender.exe'
   if f.is_file():return f
 return None
def payload(job):
 s=(job/'survey.html').read_text('utf8')
 if len(s)>256*1024**2:raise ValueError('报告过大，请检查本机原件。')
 return json.JSONDecoder().raw_decode(s.split('const D=',1)[1])[0]
def render_all(job,send,quality='normal'):
 job=job.resolve()
 if job.parent!=api.ROOT.resolve()or not api.re.fullmatch(r'[a-f0-9]{20}',job.name):raise ValueError('请选择工作台生成的原始项目。')
 path=blender();base=job/'concepts'
 if base.is_symlink() or base.resolve().parent!=job or not base.is_dir():raise ValueError('本项目没有可用于渲染的定尺布置。')
 if not path:raise ValueError('当前电脑未检测到 Blender 5.2。交互三维图仍可使用。')
 if (job/'survey.html').is_symlink():raise ValueError('本机原始报告不可用。')
 d=payload(job)
 if not d.get('job',{}).get('metric'):raise ValueError('未定尺，不能按图渲染。')
 todo=d['styles'];count=0
 def asdata(b):
  import base64
  return 'data:image/jpeg;base64,'+base64.b64encode(b).decode('ascii')
 def persist():
  sceneio.export(job,d,asdata)
  rendercount=sum(bool(s.get('render')) for s in todo)
  if not rendercount:return
  d['job']['renders']=rendercount
  template=(ENGINE/'book.html').read_text('utf8').replace('/*ROOMS*/',(ENGINE/'rooms.js').read_text('utf8'))
  raw=json.dumps(d,ensure_ascii=False,separators=(',',':'),allow_nan=False).replace('<',r'\u003c').replace('>',r'\u003e').replace('&',r'\u0026')
  temp=job/'rendered.tmp.html'
  temp.write_text(template.replace('/*MODEL*/null',raw),'utf8')
  temp.replace(job/'survey.html')
  t=job/'project.tmp.json';t.write_text(json.dumps(d['job'],indent=2,ensure_ascii=False),'utf8');t.replace(job/'project.json')
 sceneio.export(job,d,asdata)
 for i,style in enumerate(todo):
  if 'designId'not in style:continue
  id=style['designId'];params=base/(id+'.json')
  if not api.re.fullmatch('[0-2]_[0-9a-f]{20}',id) or params.resolve().parent!=base or api.sha(params)[:20]!=id[2:]:raise ValueError('布置图已改变，请重新生成。')
  if style.get('render'):
   count+=1;continue
  send(6,'绘制室内效果   '+str(i+1)+' / '+str(len(todo))+'    ·    '+style['scheme']['title'])
  with (base/(id+'.log')).open('wb') as fh:
   p=subprocess.run([str(path),'-b','--factory-startup','-t','6','--python-exit-code','2','-P',str(SCRIPT),'--',str(params),quality],cwd=base,stdout=fh,stderr=fh,stdin=subprocess.DEVNULL,creationflags=subprocess.CREATE_NO_WINDOW,timeout=3600)
  if p.returncode or not (base/(id+'.jpg')).is_file():raise ValueError('本轮室内渲染未完成。已保留图纸，稍后可再次生成。')
  persist()
  count+=1
 if not count:raise ValueError('该段只有通道或缺少可摆放家具的区域，已保留三维图。')
 persist()
 return count
if __name__=='__main__':
 print('已写入',render_all(Path(sys.argv[1]),print,sys.argv[2] if len(sys.argv)>2 else 'normal'),'张')
