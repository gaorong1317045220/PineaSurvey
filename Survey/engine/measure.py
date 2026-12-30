from session import *
import p70_metric,p70_room,p70_ai,assist
def metric(job,inputs,summary,path,review):
 names=[k for k,v in summary.items() if v.get('metric')]
 if not names:return '无可用的激光定尺段',None
 print('光斑与画面校验  复核可见性与反光',flush=True)
 checks=assist.beam(job,summary,review)
 cal=core.calibration(core.CAL)[0]
 # On a replay, use only the same selected views and same answers. Reject a modified cache.
 marker=job/'scale_input.json'
 token=digest(json.dumps(checks,ensure_ascii=False,sort_keys=True))
 if not (job/'metrics.json').exists():
  put(marker,dict(spot=token))
  p70_metric.run(job,path,names,[Path(inputs['sources'][k]) for k in names],cal)
 elif read_json(marker).get('spot')!=token:raise ValueError('光斑复核与原计算不一致，已保留原有结果')
 stats=get(job/'metrics.json')
 reason=p70_split.check(stats,names)
 if reason:return reason,None
 import mix
 mix.complete(job,path,inputs,cal,names)
 print('检测候选边界并准备面壁复核',flush=True)
 if not (job/'batch.json').exists():p70_room.prepare(job)
 sig=sha(job/'batch.json')
 if review.enabled and review.key and not review.stopped:
  p70_ai.send(job,sig)
 p70_room.render(job)
 doc=get(job/'evidence.json')
 return '',doc
if __name__=='__main__':
 job=Path(sys.argv[1])
 with core.guard(job):
  src=get(job/'input.json')
  summary={k:get(job/k/'ready.json')for k in src['sources']}
  verify_source(src)
  path=mapping(job,list(summary))
  reason,doc=metric(job,src,summary,path,assist.Reviewer(job,src['online']))
  print('metric',reason,doc['counts'] if doc else '-')
