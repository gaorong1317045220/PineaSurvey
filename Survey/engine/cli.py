"""Pinea Survey. Jobs are immutable by input and mode, never pre-account cloud consent from a folder."""
import sys,os,traceback,argparse,json,multiprocessing,time
from pathlib import Path
def preflight():
 for s in (sys.stdout,sys.stderr):
  if s:s.reconfigure(encoding='utf-8',errors='replace',line_buffering=True)
 os.environ['MPLBACKEND']='Agg'
 os.environ['MPLCONFIGDIR']=str(Path(os.environ.get('PINEA_JOBS',str(Path.home()/'Documents'/'PineaSurvey')))/'.mpl')
def explain(err):
 s=str(err).splitlines()[0] if str(err).strip() else type(err).__name__
 for msg,short in [('insufficient spread','激光光斑距离变化不足'),('weak spot support','光斑候选太少'),('wrong CSV','传感器表头不正确'),('射影','相机模型暂不可用')]:
  if msg in s:return short
 if ':\\' in s or '/' in s or 'http' in s or 'Traceback' in s:return '未形成稳定的多视角几何，请核对原片和共同视角。'
 return s[:130]
def compute(args):
 import session as ss
 from session import core,put,get,read_json
 import measure,assist,fieldlog,mix,story,p70_room
 if args.self_test:
  import p70_report,p70_html,p70_edges,p70_match,pycolmap,cv2,ezdxf
  import replay,opening_review
  assert all((Path(__file__).parent/k).is_file() for k in ('book.html','rooms.js','review_template.html')) and core.calibration(core.CAL)[0]['K'].shape==(3,3)
  assert (replay.VOICE/'window.wav').is_file()
  print('PINEA READY',pycolmap.__version__,cv2.__version__,ezdxf.__version__)
  return
 job,man=ss.initialize(args.sources,args.assist)
 with core.guard(job):
  if (job/'survey.html').is_file() and (job/'project.json').is_file() and not args.refresh:
   # Rebuild a missing trace without repeating measurement, rendering, or any MAP requests.
   if not (job/'guide.html').is_file() and (job/'input.json').is_file() and get(job/'input.json')==man:
    try:
     import replay
     replay.build(job)
    except (OSError,KeyError,ValueError,IndexError,TypeError,AttributeError,OverflowError):
     print('旧项目回放记录不完整，保留原报告。')
   print('RESULT',job/'survey.html');return
  summary=ss.inputs(job,man)
  ss.verify_source(man)
  takes=fieldlog.make(job,man,summary);put(job/'journal.json',takes)
  path=None;reason='';doc=None;relative=None
  reviewer=assist.Reviewer(job,man['online'])
  def fault(exc):
   with (job/'geometry.log').open('a',encoding='utf8')as out:traceback.print_exc(file=out)
   return explain(exc)
  if min(a['selected'] for a in summary.values())>=12:
   try:path=ss.mapping(job,list(summary))
   except (ValueError,RuntimeError,KeyError,IndexError,OSError,TypeError,AttributeError)as exc:reason=fault(exc)
  else:reason='可区分的视角不足十二帧，已保留现场手记，请从不同位置缓慢平移拍摄。'
  if path:
   if any(a.get('metric')for a in summary.values()):
    try:reason,doc=measure.metric(job,man,summary,path,reviewer)
    except (ValueError,RuntimeError,KeyError,IndexError,OSError,TypeError,AttributeError,ZeroDivisionError)as exc:reason=fault(exc)
   else:reason=next((a.get('why')for a in summary.values() if a.get('why')),'未定尺')
   if not doc:
    try:relative=mix.relative(job,path,man)
    except (ValueError,RuntimeError,KeyError,IndexError,OSError,TypeError,AttributeError)as exc:reason=fault(exc)
  sites=fieldlog.scene_review(job,takes,reviewer)
  styles=[]
  for i in range(len(assist.STYLES)):
   s=fieldlog.style(job,reviewer,takes,doc,sites,i)
   if s:styles.append(s)
  ss.verify_source(man)
  if reviewer.stopped:reason=(reason+' '+reviewer.stopped).strip()
  print('REPORT 现场记录与空间复核',flush=True)
  info=story.bind(job,man,summary,takes,sites,styles,doc,relative,reason,rev=reviewer)
  print('SAVED',info['mode'],info['rooms'],info['shots'],'reviews',info['review'],reviewer.count,reviewer.fail)
  print('RESULT',job/'survey.html')
def main():
 preflight();ap=argparse.ArgumentParser()
 ap.add_argument('sources',nargs='*',type=Path)
 ap.add_argument('--assist',action='store_true')
 ap.add_argument('--self-test',action='store_true')
 ap.add_argument('--refresh',action='store_true')
 args=ap.parse_args()
 if not args.sources and not args.self_test:ap.error('请选择录像')
 compute(args)
if __name__=='__main__':
 multiprocessing.freeze_support()
 try:main()
 except Exception as error:
  print('ERROR',explain(error),file=sys.stderr)
  if not getattr(sys,'frozen',False):traceback.print_exc()
  sys.exit(2)
