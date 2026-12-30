"""Conservative schematic, data quality and evidence trace. Coordinates in metres."""
from p70_room import *
import p70_ai as ai, p70_edges
from collections import Counter
from html import escape
from io import BytesIO
import ezdxf, csv
import matplotlib
matplotlib.use('Agg')
from matplotlib import pyplot as plt, font_manager as fm
from matplotlib.patches import Rectangle
from p70 import put
def snap(job,v,edges):
 if not edges:return None
 im=cv2.imdecode(np.fromfile(job/v['k']/'frames'/('%06d.jpg'%v['f']),np.uint8),0)
 lines=cv2.createLineSegmentDetector().detect(im)[0]
 if lines is None:return None
 x,y,u,z=lines.reshape(-1,4).T
 length=abs(z-y);valid=(length>45)&(abs(x-u)<.23*length)
 peaks=[]
 for target in np.array(edges)*.64:
  use=valid&(abs((x+u)*.5-target)<30)
  if not use.any():return None
  i=np.argmax(np.where(use,length/(12+abs((x+u)*.5-target)),0))
  peaks.append([(x[i]+u[i])*.5,(y[i]+z[i])*.5])
 return np.array(peaks,float)
def evidence(job):
 layout=get(job/'layout.json');spec=get(job/'batch.json');data=load(job)
 ans,status=ai.replay(job);T=rot(layout['angle']);o=layout['center']
 X=(next(iter(data.values()))['X'][:,:2]-o)@T
 L=np.vstack([d['L'][:,:2]-o for d in data.values()])@T
 labels={};rows=[];alerts=[];openings=[];risk_tasks=[];actions={}
 grid=layout['grid']
 for w in layout['walls']:
  tasks=[t for t in spec['tasks'] if t['wall']==w['id']];w['labels']=[];w['openings']=[]
  for t in tasks:
   k=t['id']
   if k not in ans:continue
   v=ans[k]
   same=v['same']=='yes' and v['surface']!='unknown' and v['surface'] in (v['left'],v['right'])
   semantic=p70_edges.kind(v)
   if semantic:same=True
   risk=v['risk']!='clear' or v['surface'] in ('glass','screen','desk','rack','cabinet') or not same
   if same:w['labels'].append(semantic or v['surface'])
   if risk:risk_tasks.append(t)
   if v['zone'] not in ('unknown','other'):
    cells=[]
    for view in t['views']:
     pt=(data[view['k']]['C'][view['i'],:2]-o)@T
     cell=tuple(int(np.searchsorted(g,x)-1) for x,g in zip(pt,grid))
     cells.append(cell)
    if cells[0]==cells[1]:labels.setdefault(cells[0],Counter())[v['zone']]+=1
   edge=p70_edges.fit(job,data,w,t,v,layout) if semantic else None
   if semantic and edge is None:
    alerts.append((w['id']+' / '+k,'疑似'+ai.SURF[semantic]+'，边线未通过多视角校验。请横移补拍完整外框。'))
   if edge and any(max(edge['a'],e['a'])<min(edge['b'],e['b']) for e in w['openings']):edge=None
   if edge:
    edge['verified_clear_width']=False
    w['openings'].append(edge);openings.append((w['id'],edge))
    if edge['kind']=='window':alerts.append((w['id']+' / '+k,'当前只能确认窗格线，补拍窗框最外两端、上沿和窗台。'))
   act=[]
   if risk:
    act.append('标记局部风险')
    if not edge and not semantic:
     instruction='换角度拍清后方边界，避免将前景当墙。' if same else '两个视角无法确认相同构件，请从正面和侧面各拍一次。'
     alerts.append((w['id']+' / '+k,instruction))
   if same:act.append('保留材质候选')
   if edge:act.append(str(len(edge['views']))+' 个本地视角支持框线候选')
   elif v['opening'] in ('door','window'):act.append('门窗边缘待核')
   actions[k]='、'.join(act) or '仅记录'
  q=w['q'];cuts=np.linspace(w['lo'],w['hi'],int(np.ceil((w['hi']-w['lo'])/.30))+1)
  for a,b in zip(cuts,cuts[1:]):
   mid=(a+b)/2
   def count(Y):return int(sum((abs(Y[:,q]-w['z'])<.15)&(Y[:,1-q]>=a)&(Y[:,1-q]<b)))
   nl,nx=count(L),count(X)
   risky=any(t['wall']==w['id'] and abs(t['u']-mid)<.55 for t in risk_tasks)
   base='joint' if supported(nl,nx) else ('single' if nl>=3 or nx>=9 else 'gap')
   state='review' if risky and base!='gap' else base
   if any(abs(v['u']-mid)<.37 for v in w['cross']):state='passage'
   parts=[a]+sorted(set(z for e in w['openings'] for z in [e['a'],e['b']] if a<z<b))+[b]
   for lo,hi in zip(parts,parts[1:]):
    tag=next((e['kind'] for e in w['openings'] if e['a']<=(lo+hi)/2<=e['b']),state)
    rows.append(dict(wall=w['id'],a=point(w,lo),b=point(w,hi),laser=nl,visual=nx,state=tag,base=base,support_bin=[a,b]))
  if any(r['state']=='gap' and r['wall']==w['id'] for r in rows):alerts.append((w['id'],'沿墙横移补扫虚线处，保留两侧转角和墙顶交线。'))
  if not tasks:alerts.append((w['id'],'缺少能共同观察该边界的视角。'))
  if w['cross'] and not any(e['kind']=='door' for e in w['openings']):alerts.append((w['id'],'轨迹穿过候选分界，门宽未核定。请从两侧拍全框。'))
 zones={}
 for i in range(len(grid[0])-1):
  for j in range(len(grid[1])-1):
   votes=labels.get((i,j),Counter()).most_common()
   if votes and votes[0][1]>=2 and (len(votes)==1 or votes[0][1]>votes[1][1]):zones[f'{i}-{j}']=ai.ZONE[votes[0][0]]
 return layout,data,ans,status,actions,alerts,rows,zones,openings,X,L
def report(job):
 layout,data,ans,status,actions,alerts,rows,zones,openings,X,L=evidence(job)
 from p70_split import consistency
 validity=consistency(job)
 put(job/'repeat_check.json',validity)
 alerts.extend(('尺寸复核',u) for u in validity['warnings'])
 metrics=get(job/'metrics.json');spec=get(job/'batch.json');grid=layout['grid'];o=layout['center'];T=rot(layout['angle'])
 x,y=grid;dx=x[-1]-x[0];dy=y[-1]-y[0]
 fm.fontManager.addfont(str(CAL.parent/'NotoSansSC-VF.ttf'))
 plt.rcParams.update({'font.family':'Noto Sans SC','axes.unicode_minus':False,'svg.fonttype':'path'})
 ink='#172f43';teal='#007f78';amber='#af4b17'
 palette={'joint':ink,'single':'#8197a5','gap':'#cc894c','passage':'#b56524','review':'#b96529','door':teal,'window':'#188dba'}
 counts=Counter(r['state'] for r in rows)
 def draw(detail):
  fig=plt.figure(figsize=(11,9.2),facecolor='white')
  ax=fig.add_axes([.043,.135,.91,.73]);ax.set_aspect('equal');ax.axis('off')
  ax.set_xlim(x[0]-.95,x[-1]+.95);ax.set_ylim(y[0]-.95,y[-1]+.95)
  fig.text(.05,.936,'02    观测分布与行走路线' if detail else '01    建筑轮廓与通行关系',fontsize=20,color=ink,weight='bold')
  fig.text(.05,.898,'PINEA SURVEY     ·     '+str(len(data))+' 段录像      ·      面壁复核 '+str(len(ans))+' / '+str(len(status))+'      ·      候选图，未作现场尺量验证',color='#526878',fontsize=11)
  if detail:
   ax.scatter(*X.T,s=.55,c='#748896',alpha=.45,lw=0)
   for i,(k,d) in enumerate(data.items()):
    P=(d['C'][:,:2]-o)@T;Y=(d['L'][:,:2]-o)@T;color=['#1468b8','#d26c20','#157c71','#ad5284'][i%4]
    ax.scatter(*Y.T,s=3,c=color,alpha=.7,lw=0)
    for seg in np.split(P,np.flatnonzero(np.diff(d['t'])>.92)+1):ax.plot(*seg.T,c=color,lw=1.1)
    ax.scatter(*P[0],c=color,s=48,ec='white',zorder=4)
  else:
   idx=0
   for j in reversed(range(len(y)-1)):
    for i in range(len(x)-1):
     idx+=1
     w=x[i+1]-x[i];h=y[j+1]-y[j]
     ax.add_patch(Rectangle((x[i],y[j]),w,h,color=['#eff7f7','#f5f6f0'][(i+j)%2],ec='none'))
     cx=x[i]+w/2;cy=y[j]+h/2
     ax.text(cx,cy,'区域 %02d'%idx+'    '+zones.get(f'{i}-{j}',''),ha='center',va='center',fontsize=14,weight='bold',color=ink)
     ax.annotate(f'约 {w:.1f} × {h:.1f} m',(cx,cy),xytext=(0,-23),textcoords='offset points',ha='center',color='#526878',fontsize=11)
  if not detail:
   for q,values in enumerate(grid):
    v=grid[1-q][-1] if q==0 else grid[1-q][0]
    side=1 if q==0 else -1
    def pos(u,off):
     return (u,v+off*side) if q==0 else (v+off*side,u)
    for tick in values:
     ax.plot(*zip(pos(tick,.22),pos(tick,.76)),color='#7993a0',lw=.63)
     ax.plot(*zip(pos(tick-.065,.49),pos(tick+.065,.62)),color=ink,lw=1.1)
    for a,b in zip(values,values[1:]):
     ax.plot(*zip(pos(a,.55),pos(b,.55)),color='#7993a0',lw=.65)
     ax.text(*pos((a+b)/2,.55),f'≈ {b-a:.2f} m',rotation=90*q,ha='center',va='center',fontsize=9,color=ink,bbox=dict(fc='white',ec='none',pad=1.3))
  for r in rows:
   z=r['state'];weak=z in ('review','gap')
   if z in ('door','window','passage'):continue
   ax.plot(*np.stack((r['a'],r['b'])).T,color=ink if detail else palette[z],lw=1 if detail else (1.6 if weak else 6),ls='--' if weak or detail else '-',solid_capstyle='butt',alpha=.6 if detail else 1)
  for w in layout['walls']:
   mid=point(w,(w['lo']+w['hi'])/2)
   labels=' / '.join(dict.fromkeys(('玻璃?' if v=='glass' else ai.SURF[v]+'?') for v in w['labels'] if v in ('glass','door','window') and not any(e['kind']==v for e in w['openings'])))
   for e in w['openings']:
    color=palette[e['kind']];normal=np.eye(2)[w['q']]
    ends=np.stack([point(w,e['a']),point(w,e['b'])])
    for off in [-.055,.055]:ax.plot(*(ends+off*normal).T,color=color,lw=1.6)
    for end in ends:ax.plot(*np.stack([end-.10*normal,end+.10*normal]).T,color=color,lw=2.2)
    if not detail:
     sign=1 if w['z']==grid[w['q']][0] else -1
     p=np.mean(ends,axis=0)+normal*sign*.91
     ax.annotate(e['task']+(' 窗格?' if e['kind']=='window' else ' 门框?'),np.mean(ends,axis=0),xytext=p,ha='center',va='center',fontsize=9,color=color,weight='bold',arrowprops=dict(arrowstyle='-',color=color),bbox=dict(fc='white',ec='none',pad=1))
   name=w['id']+(('  '+labels) if labels and not detail else '')
   ax.annotate(name,mid,color=teal if w['inner'] else ink,fontsize=10,weight='bold',ha='center',va='center',bbox=dict(fc='white',ec='none',pad=2))
   if w['cross'] and not detail and not any(e['kind']=='door' for e in w['openings']):
    P=point(w,np.median([c['u'] for c in w['cross']]))
    ax.annotate('玻璃门候选' if any(ans.get(i,{}).get('surface')=='glass' and ans.get(i,{}).get('opening')=='door' and ans.get(i,{}).get('same')=='yes' for i in w['requests']) else '通行候选',P,xytext=(-23,20),textcoords='offset points',ha='center',fontsize=9,color=amber,arrowprops=dict(arrowstyle='->',color=amber))
  fig.text(.05,.072,'灰点为视觉特征   /   彩点为激光投影   /   彩线为各段轨迹   /   超过 0.92 秒的空档不连线' if detail else '深色为双源支持    /    灰色为单源支持    /    橙色虚线为待复核    /    蓝绿色为门窗候选',fontsize=11,color=ink)
  fig.text(.05,.034,('尺寸待复测    /    ' if validity['warnings'] else '')+'正交近似  ·  图面方向不代表正北  ·  边界可能含玻璃、家具或前景  ·  不可用于下料或施工',color='#617784',fontsize=10)
  fig.savefig(job/('evidence.png' if detail else 'plan.png'),dpi=138)
  if not detail:
   fig.savefig(job/'plan.svg')
   xy={}
   for task in spec['tasks']:
    w=next(w for w in layout['walls'] if w['id']==task['wall'])
    a,b=fig.transFigure.inverted().transform(ax.transData.transform(point(w,task['u'])))
    xy[task['id']]=[a*100,(1-b)*100]
   put(job/'pins.json',xy)
  plt.close(fig)
 draw(False);draw(True)
 doc=ezdxf.new('R2010',setup=True);doc.units=4;ms=doc.modelspace()
 for j,layer in enumerate(palette):
  doc.layers.add(layer.upper(),color=[7,8,30,30,1,4,5][j],linetype='DASHED' if layer in ('gap','review') else 'CONTINUOUS')
 for r in rows:
  if r['state'] not in ('door','window','passage'):ms.add_line(r['a']*1000,r['b']*1000,dxfattribs={'layer':r['state'].upper()})
 doc.header['$LTSCALE']=20
 ms.add_text('P7   DRAFT ONLY   /   mm   /   NOT FOR CONSTRUCTION',height=135).set_placement((x[0]*1000,y[0]*1000-460))
 for w in layout['walls']:ms.add_text(w['id'],height=110).set_placement(point(w,(w['lo']+w['hi'])/2)*1000+80)
 for w in layout['walls']:
  for e in w['openings']:
   ends=np.stack([point(w,e['a']),point(w,e['b'])])*1000
   normal=np.eye(2)[w['q']];attr={'layer':e['kind'].upper()}
   for off in (-55,55):ms.add_line(*(ends+off*normal),dxfattribs=attr)
   for end in ends:ms.add_line(end-100*normal,end+100*normal,dxfattribs=attr)
   ms.add_text(e['task']+' ?',height=100,dxfattribs=attr).set_placement(ends.mean(axis=0)+normal*180)
 doc.layers.add('ESTIMATE_MM',color=8)
 for q,values in enumerate(grid):
  for a,b in zip(values,values[1:]):
   base=(a*1000,y[-1]*1000+560) if q==0 else (x[0]*1000-560,a*1000)
   p1=(a*1000,y[-1]*1000) if q==0 else (x[0]*1000,a*1000)
   p2=(b*1000,y[-1]*1000) if q==0 else (x[0]*1000,b*1000)
   ms.add_linear_dim(base=base,p1=p1,p2=p2,angle=90*q,text='~'+str(round((b-a)*100)*10),override={'dimtxt':110,'dimasz':80,'dimexe':90,'dimexo':85,'dimgap':52},dxfattribs={'layer':'ESTIMATE_MM'}).render()
 doc.saveas(job/'plan.dxf')
 with (job/'measurements.csv').open('w',encoding='utf-8-sig',newline='') as file:
  c=csv.writer(file);c.writerow(['项目','图面跨度估计_m','依据','状态','重跑_m','两次差值_cm'])
  def span(label,val):
   second=validity['delta'].get(label)
   status='差异超限，请现场复测' if validity['warnings'] else '未经尺量验证'
   suffix=[round(second['repeat'],3),round(second['delta']*100,1)] if second else ['','']
   c.writerow([label,round(val,3),'对面候选线',status]+suffix)
  for i,w in enumerate(np.diff(x)):span('X'+str(i+1),w)
  for i,h in enumerate(np.diff(y)):span('Y'+str(i+1),h)
  for wid,e in openings:c.writerow([wid+(' 窗格线' if e['kind']=='window' else ' 门框线'),round(e['b']-e['a'],2),e['task'],'可见框线间距候选，可能仅为分格，不代表净宽','',''])
 put(job/'evidence.json',dict(layout=layout,segments=rows,ai=ans,status=status,actions=actions,alerts=alerts,zones=zones,openings=openings,counts=dict(counts),construction_ready=False))
 from p70_html import write
 write(job,metrics,spec,layout,data,ans,status,actions,alerts,counts,zones,openings)

