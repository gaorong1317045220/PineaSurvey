"""Furniture studies, completely independent of dimensional outputs.

Each item has a real footprint in the report XY frame. Height, size, placement and
walkable routes are proposals. Door crossings and window hints stay on their walls.
"""
from pathlib import Path
import math,json,collections
import numpy as np
TITLES=[
 ('长岛共创','把人聚在桌边','中央拼接长桌，搭配共享装配岛。两侧留出绕行位置，低柜承接工具。'),
 ('双排专注','把中间留给通行','工位分列到两侧，中间留出连续通道。设备台和办公桌分区布置。'),
 ('会客展廊','让来访和专注各有位置','用矮展台和坐席组织会客区。格栅后留独立工位，设备区布置样机台。')]
CATEGORIES=dict(desk='工位',bench='装配长台',island='共创长桌',stool='高脚凳',chair='办公椅',cab='低柜',plant='绿植',sofa='会客沙发',lounge='单椅',screen='格栅',case='展台',round='圆几',rug='地毯',board='演示架',rack='工具架',roundrug='圆毯')
def footprint(it):
 x,y,a,b=it['x'],it['y'],it['w'],it['d']
 if it['rot']%2:a,b=b,a
 return [x-a/2,y-b/2,x+a/2,y+b/2]
def overlap(a,b,p=0):return a[0]<b[2]+p and a[2]+p>b[0] and a[1]<b[3]+p and a[3]+p>b[1]
def transform(o,u,v):
 w=o['s']
 # Interior side comes first in the local cell.
 return (u,w['at']+v*o['f']) if w['axis'] else (w['at']+v*o['f'],u)
def boundary(s,box):
 x,y,X,Y=box;guards=[];openings=[];high=[]
 for w in s['walls']:
  if w['axis']:lo,hi,left,right=y,Y,x,X
  else:lo,hi,left,right=x,X,y,Y
  if abs(w['at']-lo)>.025 and abs(w['at']-hi)>.025:continue
  for p in w['parts']:
   a,b=p['a'],p['b']
   if b<left or a>right:continue
   o=dict(s=w,p=p,f=1 if abs(w['at']-lo)<.025 else -1)
   if p['kind']=='window':
    A=transform(o,a-.20,-.08);B=transform(o,b+.20,.78)
    high.append([*map(min,zip(A,B)),*map(max,zip(A,B))]);continue
   reach=max(.98,min(1.7,(b-a)/2+.27 if p['desc']=='双开门' else (b-a)+.24))
   A=transform(o,a-.21,-.12);B=transform(o,b+.21,reach)
   guards.append([*map(min,zip(A,B)),*map(max,zip(A,B))])
   openings.append((transform(o,(a+b)/2,.58),transform(o,(a+b)/2,0)))
 return openings,guards,high
def route(limits,entry,obstacles,gap=.38):
 """Raster corridor check in each zone. Uses proposed furniture only."""
 if not entry:return None,[]
 x,y,X,Y=limits
 dx=max(.095,(X-x)/185,(Y-y)/185)
 gx=np.arange(x+.43,X-.41,dx);gy=np.arange(y+.43,Y-.41,dx)
 if min(len(gx),len(gy))<4:return False,[]
 ok=np.ones((len(gy),len(gx)),bool)
 for l,b,r,t in obstacles:
  ok[np.ix_((gy>=b-gap)&(gy<=t+gap),(gx>=l-gap)&(gx<=r+gap))]=False
 ls=[]
 for (u,v),threshold in entry:
  target=(int(np.argmin(abs(gy-v))),int(np.argmin(abs(gx-u))))
  if not ok[target]:return False,[]
  ls.append(target)
 seed=ls[0];dist={seed:0};back={};q=collections.deque([seed])
 while q:
  b,a=q.popleft()
  for by,ax in ((b-1,a),(b+1,a),(b,a-1),(b,a+1)):
   if 0<=ax<ok.shape[1]and 0<=by<ok.shape[0]and ok[by,ax]and (by,ax)not in dist:
    back[by,ax]=(b,a);dist[by,ax]=dist[b,a]+1;q.append((by,ax))
 if not all(v in dist for v in ls):return False,[]
 if len(dist)*dx**2<min(1.12,(X-x)*(Y-y)*.22):return False,[]
 # Demonstrate a connection to other doors or a point well inside the room.
 if len(ls)==1:
  ls.append(min(dist,key=lambda q:(gx[q[1]]-(x+X)/2)**2+(gy[q[0]]-(y+Y)/2)**2))
 paths=[]
 for index,end in enumerate(ls[1:],1):
  p=[end]
  while p[-1]!=seed:p.append(back[p[-1]])
  short=[]
  for b,a in p:
   v=(round(float(gx[a]),3),round(float(gy[b]),3))
   if len(short)>1 and (short[-2][0]==v[0] or short[-2][1]==v[1]):short.pop()
   short.append(v)
  start=entry[0][1];front=entry[0][0]
  output=[start,front]+short[::-1]
  if index<len(entry):output.extend(entry[index])
  paths.append(output)
 return True,paths
def propose(bounds,struct,scheme,use):
 x,y,X,Y=bounds;sx,sy=X-x,Y-y
 flip=sx<sy
 a,b=(sy,sx)if flip else(sx,sy)
 if min(a,b)<2.35 or a<3.2 or '走廊'in use or '过道'in use:return [],[],None
 enter,guards,high=boundary(struct,bounds)
 proto=[]
 def add(tag,X,Y,w,d,rot=0,group='',priority=1):
  # Rotate a whole layout into a narrower bay, never resize an individual door.
  r=(rot+(1 if flip else 0))%4
  px,py=(x+b-Y,y+X)if flip else(x+X,y+Y)
  proto.append(dict(kind=tag,x=round(px,4),y=round(py,4),w=round(w,3),d=round(d,3),rot=r,g=group or str(len(proto)),p=priority))
 tool=any(v in use for v in ['设备','实验','车间','制作','机房','工坊'])
 cx=a*.44;cy=b*.50
 if scheme==0:
  le=min(3.95,a*.50)
  n=min(4,int(le/.84));dep=1.22 if b>3.75 else .84
  add('bench'if tool else'island',cx,cy,le,dep,0,'shared',9)
  for side in [-1,1]:
   for j in range(n):
    add('stool' if tool else 'chair',cx+((j+.5)/n-.5)*le,cy+side*(dep/2+.42),.48,.48,0 if side<0 else 2,'shared' if b>3.70 else '',5)
  add('rug',cx,cy,le+.73,dep+1.56,priority=0)
  add('rack' if tool else 'cab',cx,b-.40,min(3.04,a*.39),.41,2,priority=3)
  add('cab',cx,.40,min(a*.3,2.51),.42,0,priority=3)
  add('board',.82,b*.50,min(b*.35,1.5),.43,1,priority=1)
  add('plant',a*.74,.64,.56,.56)
  add('plant',a*.74,b-.64,.56,.56)
  add('plant',.60,.60,.48,.48)
 elif scheme==1:
  n=max(1,min(4,int((a-2.15)/1.52)))
  for side in (-1,1):
   for j in range(n):
    u=.8+(j+.5)*min(1.51,(a-1.6)/n)
    g='D%d%d'%(side,j)
    add('desk',u,.63 if side<0 else b-.63,1.43,.76,2 if side<0 else 0,g,8)
    add('chair',u,1.41 if side<0 else b-1.41,.55,.53,2 if side<0 else 0,g,7)
  add('cab',.52,b/2,min(1.62,b*.30),.43,1,priority=4)
  add('plant',a*.789,b*.265,.54,.54)
  add('plant',a*.789,b*.735,.54,.54)
  if tool:add('case',a*.31,b*.5,1.36,.56,priority=1)
 else:
  if tool:
   # Gallery samples, a perpendicular screen and a secluded workbench.
   add('case',a*.22,b*.32,1.56,.86,0,priority=7)
   add('case',a*.41,b*.62,1.25,.87,1,priority=7)
   add('case',a*.21,b*.75,1.15,.69,0,priority=6)
   add('cab',a*.32,.43,2.55,.46,priority=4)
   add('board',a*.28,b-.53,1.75,.43,2,priority=2)
  else:
   u,v=a*.33,b*.52
   add('sofa',u,v+1.12,2.63,.84,2,priority=8)
   add('sofa',u-1.83,v-.08,1.95,.82,3,priority=8)
   add('round',u-.18,v-.10,.88,.88,priority=7)
   add('round',u+.48,v-.41,.48,.48,priority=5)
   add('roundrug',u-.28,v,3.33,3.33,priority=0)
   add('lounge',u+1.05,v-.67,.86,.81,1,priority=6)
   add('cab',u,.46,2.65,.53,priority=3)
   add('plant',u+1.74,v+.92,.57,.57)
  add('screen',a*.574,b*.53,min(3.22,b*.57),.17,1,priority=6)
  add('desk',a*.71,b*.5,1.74,.77,1,'focus',8)
  add('chair',a*.71+.77,b*.5,.55,.54,1,'focus',8)
  add('cab',a*.703,.58,1.83,.50,0,priority=3)
  add('plant',a*.67,b-.78,.65,.65)
  add('plant',.64,.69,.56,.56)
 groups={}
 for tag in proto:groups.setdefault(tag['g'],[]).append(tag)
 groups=sorted(groups.values(),key=lambda gr:-max(it['p']for it in gr))
 res=[];obstacles=[]
 def accept(proposal):
  placed=[]
  for item in proposal:
   box=footprint(item)
   if box[0]<x+.132 or box[1]<y+.132 or box[2]>X-.132 or box[3]>Y-.132:return False
   if item['kind'] in ('rug','roundrug'):continue
   if any(overlap(box,b,.035)for b in guards+obstacles+placed):return False
   if item['kind'] in ('board','plant','screen','rack','desk') and any(overlap(box,b)for b in high):return False
   placed.append(box)
  if placed and enter and route(bounds,enter,obstacles+placed)[0] is False:return False
  obstacles.extend(placed)
  res.extend(proposal)
  return True
 for gr in groups:
  if accept(gr):continue
  if max(it['p']for it in gr)>=5:
   for du,dv in ((-.25,0),(.25,0),(0,.25),(0,-.25),(-.55,0),(.55,0),(0,.54),(0,-.54)):
    if accept([dict(it,x=round(it['x']+du,4),y=round(it['y']+dv,4))for it in gr]):break
   else:
    if gr[0]['kind'] in ('island','bench','desk'):accept([gr[0]])
 if len(res)<2:return [],[],None
 result,paths=route(bounds,enter,obstacles)
 return [{k:v for k,v in item.items()if k not in ('p','g')}for item in res],paths,result
def create(model,scheme):
 assert scheme in (0,1,2)
 struct=model['structure'];X,Y=model['base']
 details=[];paths=[];checks=[];rooms=[]
 for i,(l,r)in enumerate(zip(X,X[1:])):
  for j,(b,t)in enumerate(zip(Y,Y[1:])):
   name=model['zones'][i*(len(Y)-1)+j][2]
   f,p,c=propose((l,b,r,t),struct,scheme,name)
   details.extend(f);paths.extend(p)
   rooms.append(dict(label=name,items=len(f),path=c))
   if c!=None:checks.append(c)
 counts=collections.Counter(k['kind']for k in details)
 blocks=[f'{v} {CATEGORIES[k]}'for k,v in counts.items()if k not in ('plant','rug','chair','stool','roundrug')]
 title,theme,story=TITLES[scheme]
 summary='、'.join(blocks[:5])
 if not details:story='该区域较小或为通道，保留空置，待核对现场通行需要。'
 return dict(id=scheme,title=title,theme=theme,story=story,items=details,paths=paths,connected=(all(checks) if checks else None),rooms=rooms,counts=counts,summary=summary,seats=sum(counts[k]for k in ('chair','stool','lounge')))
if __name__=='__main__':
 import sys
 job=Path(sys.argv[1])
 s=(job/'survey.html').read_text('utf8')
 data=json.JSONDecoder().raw_decode(s.split('const D=',1)[1])[0]
 for j in range(3):
  o=create(data['model'],j)
  print(j,o['counts'],o['rooms'])
  (job/('furniture_%d.json'%j)).write_text(json.dumps(o,ensure_ascii=False,indent=2),'utf8')
