"""Derive a separate, reversible architectural interpretation for display.
No synthetic wall return, furniture item or inferred opening is a measured span.
"""
import math
import numpy as np
from session import *
import p70_room as pr,wallstudy
from scipy.spatial.distance import pdist
def candidate(job,t,w,layout,data,kind,high_check=False):
 """Collect independent upright/rail votes on the supporting plane. Return a display interval only."""
 pos,V,H=wallstudy.views(job,t,w,data,layout)
 n=len(V)
 if n<4:return
 target=t['u'];door=kind=='door';lp=wallstudy.peaks(V)[:24];hp=wallstudy.peaks(H,.044)[:24]
 def votes(x):
  return {i for i,a in enumerate(V) if np.any((abs(a[:,0]-x)<.068)&(a[:,2]-a[:,1]>(.43 if door else .27))&(a[:,2]>.05)&(a[:,1]<(min(t['level'],.99) if high_check and not door and t['level']>.52 else .52)))}
 B={x:votes(x)for x,c,l,h in lp}
 best=None
 for a,A,la,ha in lp:
  if a>target-.19 or a<w['lo']+.07:continue
  for b,F,lb,hb in lp:
   if b<target+.19 or b>w['hi']-.07:continue
   width=b-a
   if not ((.72 if door else .68)<width<(2.65 if door else 4.8)):continue
   common=B[a]&B[b]
   if len(common)<max(3,n*.125):continue
   if max(pdist([pos[i][2]for i in common]))<.28:continue
   if min(ha,hb)-max(la,lb)<(.35 if door else .20):continue
   center=(a+b)*.5
   if door and (max(la,lb)>-.23 or min(ha,hb)<.17):continue
   if abs(center-target)>.43*width:continue
   rails=[]
   for y,C,l,h in hp:
    if not (.32<y<1.48 if door else -.7<y<1.48):continue
    if min(b,h)-max(a,l)<width*.50 or min(ha,hb)<y-.38 or max(la,lb)>y+.26:continue
    obs={j for j,hori in enumerate(H) if np.any((abs(hori[:,0]-y)<.079)&((np.minimum(b,hori[:,2])-np.maximum(a,hori[:,1]))>width*(.34 if door else .31)))}
    if len(obs&common)<2:continue
    rails.append((len(obs&common),y,len(obs)))
   if not rails:continue
   coh,y,cnt=max(rails)
   high=not door and max(la,lb)>.50
   if not door and min(ha,hb)<.25:continue
   if high:
    if not high_check or min(la,lb)<.15 or max(la,lb)>.98 or abs(ha-hb)>.28 or abs(la-lb)>.36:continue
    if min(len(common),coh)<4 or not max(la,lb)-.16<t['level']<min(ha,hb)+.16:continue
    if len([r for r in rails if max(la,lb)-.17<=r[1]<=min(ha,hb)+.18 and r[0]>=2])<2:continue
   merit=(min(len(B[a]),len(B[b]))+len(common)*1.5+coh*1.2+cnt*.36)/n - .52*abs(center-target) - (.17*abs(width-.95) if door else .08*abs(width-1.42))
   if not best or merit>best[0]:
    best=(merit,dict(a=a,b=b,views=len(common),rail=y,n=n,match=coh,frames=[[pos[i][0],int(pos[i][1])] for i in sorted(common)]))
    if high:best[1]['high']=[float(max(la,lb)),float(min(ha,hb))]
 if best and best[0]>.5:return best[1]
 # Passage camera poses can be on opposite sides of a narrow glazed leaf.
 # Without paired jambs, require the crossing, a repeated header and two
 # separately supported uprights. Never promote this to the measured layer.
 if not (door and w['inner'] and any(abs(e['u']-target)<.3 for e in w['cross'])):return
 byrail=[]
 for a,A,la,ha in lp:
  if not (w['lo']+.06<a<target-.24 and la<-.12 and ha>.21 and A>=5):continue
  for b,F,lb,hb in lp:
   if not (target+.24<b<w['hi']-.06 and .72<b-a<1.9 and lb<-.12 and hb>.21 and F>=5):continue
   for h,nr,l,r in hp:
    if not (.32<h<1.1 and abs((a+b)/2-target)<.22 and min(ha,hb)>h-.18):continue
    long=set();ends1=set();ends2=set()
    for j,hori in enumerate(H):
     for y,lo,hi in hori[abs(hori[:,0]-h)<.085]:
      if min(hi,b)-max(lo,a)<.57*(b-a):continue
      long.add(j)
      if abs(lo-a)<.17:ends1.add(j)
      if abs(hi-b)<.16:ends2.add(j)
    if len(long)<4 or min(len(ends1),len(ends2))<2:continue
    if max(pdist([pos[i][2]for i in long]))<.42:continue
    score=len(long)+len(ends1)+len(ends2)+.3*min(A,F)-8*abs((a+b)/2-target)
    byrail.append((score,dict(a=a,b=b,views=len(long),rail=h,n=n,match=len(ends1&ends2),header=True,frames=[[pos[i][0],int(pos[i][1])] for i in sorted(long)])))
 if byrail:return max(byrail,key=lambda v:v[0])[1]
def make(job,d,review=None):
 spec=get(job/'batch.json');layout=d['layout'];data=pr.load(job);members=[];wall_recs=[]
 xx,yy=map(np.asarray,layout['grid'])
 # Height anchors are for display only. Clamp gross outliers; neither one feeds the solver.
 pts=next(iter(data.values()))['X'][:,2]
 pts=pts[np.isfinite(pts)]
 elev=float(np.percentile(pts,1)) if len(pts)>100 else -1.55
 if not -2.1<elev<-.86:elev=-1.55
 tall=float(np.clip(np.percentile(pts,99.6)-elev,2.7,4.1)) if len(pts)>100 else 3.
 hints={m['id']:m for m in spec.get('tasks',[])}
 supplemental=[]
 if review is not None and review.enabled:
  import opening_review
  cover=[dict(id=w['id'],parts=[r for wid,r in d['openings'] if wid==w['id']]) for w in layout['walls']]
  supplemental=opening_review.supplement(job,d,cover,data,review,candidate)
 for w in layout['walls']:
  wall=dict(id=w['id'],axis=w['q'],at=w['z'],lo=w['lo'],hi=w['hi'],inside=w['inner'],parts=[])
  wall_recs.append(wall)
  def add(a,b,ty,task,tier,views,detail=None):
   a,b=max(a,w['lo']+.045),min(b,w['hi']-.045)
   if b-a<.26 or any(a<x['b']+.12 and b>x['a']-.12 for x in wall['parts']):return
   val=d['ai'].get(task,{})
   glass=val.get('surface')=='glass' or '玻璃' in val.get('evidence','')
   desc={'door':('玻璃门' if glass else '双开门' if '双开' in val.get('evidence','') and b-a>1.1 else '房门'),'window':'窗','passage':'通行口'}[ty]
   bottom=0 if ty!='window' else .94
   cap=2.12 if ty!='window' else min(tall-.24,2.57)
   if detail and 'rail' in detail:
    rail=detail['rail']-elev
    if ty=='door'and 1.85<rail<2.65:cap=rail
    if ty=='window'and .75<rail<1.85:bottom=rail;cap=min(tall-.20,max(bottom+.62,2.26))
   if detail and ty=='door' and 'level' in detail and 1.82<detail['level']-elev<2.6:cap=detail['level']-elev
   if detail and ty=='window' and 'high' in detail:
    lo,hi=detail['high'];bottom=min(tall-.7,max(.90,lo-elev));cap=min(tall-.16,max(bottom+.42,hi-elev))
   assert not (bottom>=cap)
   part=dict(task=task,kind=ty,desc=desc,tier=tier,a=a,b=b,glass=glass,wall=w['id'],views=views,base=bottom,top=cap,
             railvotes=(detail or {}).get('match'),photos=(detail or {}).get('frames',[])[:12],openings_verified=False)
   wall['parts'].append(part);members.append(part)
   return part
  for wid,e in d['openings']:
   if wid==w['id']:add(e['a'],e['b'],e['kind'],e['task'],'frame',len(e['views']),e)
  for task in w.get('requests',[]):
   t=hints.get(task);r=d['ai'].get(task,{})
   if not t or r.get('same')!='yes' or r.get('opening')not in ('door','window') or r.get('surface')not in ('glass','door','window'):continue
   if any(v['task']==task or v['a']-.25<t['u']<v['b']+.25 for v in wall['parts']):continue
   if r.get('risk') not in ('clear','blocked'):continue
   cross=any(abs(e['u']-t['u'])<.48 for e in w['cross'])
   ty=r['opening']
   if cross and ty=='window':continue
   pick=candidate(job,t,w,layout,data,ty)
   if pick:add(pick['a'],pick['b'],ty,task,'header' if pick.get('header') else 'blocked' if r['risk']=='blocked' else 'inferred',pick['views'],pick)
  for finding in supplemental:
   t=finding['task'];pick=finding.get('match')
   if t['wall']!=w['id'] or not pick:continue
   part=add(pick['a'],pick['b'],t['kind'],finding['id'],'survey',pick['views'],pick)
   if part:
    finding['used']=True
    finding['reason']='本机从 %d 个视角找到共视框线，加入示意层。未写入实测层或 DXF。'%pick['views']
  for e in w['cross']:
   u=e['u']
   if not any(v['a']-.08<=u<=v['b']+.08 for v in wall['parts']):
    add(u-.43,u+.43,'passage',None,'track',0)
  wall['parts'].sort(key=lambda x:x['a'])
 for i,p in enumerate(members):p['no']=i+1
 result=dict(walls=wall_recs,height=tall,level=elev,display_only=True,coordinate_unit='m',warnings='墙体补齐、开向、门高、窗台、陈设及推定框位仅供示意，未写回测量图纸。')
 put(job/'opening_support.json',supplemental)
 put(job/'assembly.json',result)
 return result
if __name__=='__main__':
 from pathlib import Path
 import sys
 job=Path(sys.argv[1]);cv2.setNumThreads(1);s=make(job,get(job/'evidence.json'))
 for wall in s['walls']:
  for item in wall['parts']:print(item['wall'],item['task'],item['desc'],item['tier'],item['views'],item['railvotes'],np.round([item['a'],item['b'],item['base'],item['top']],2))

