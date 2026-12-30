"""Bounded local evidence preview for P6.9. No frame conversion, I/O, pose locks or MAP calls.

Score components are an operator aid, not the percentage of physical floor area.
Maximum 99. A repeated heading or range cannot certify a wall. A room label
never adds geometric evidence. All XY data belongs to one Guide epoch.
"""
from math import atan2,cos,sin,hypot,isfinite
from coverage63 import STEP,_support

ROOMS=('办公室','设备间','走廊','客厅','卧室','厨房','卫生间','待辨认','其他','其他空间')
NAMES={'wall':'墙段','door':'门框','window':'窗框','glass':'玻璃边框','corner':'墙角'}
EDGES={'top':'上沿','bottom':'下沿','left':'左侧','right':'右侧'}
RING=[(cos(i*STEP),-sin(i*STEP)) for i in range(12)]

def _turn(a,b):
    return atan2(sin(a-b),cos(a-b))

def _quality(item):
    kind=item.get('kind',item.get('target','other'))
    name=NAMES.get(kind,'目标')
    edge=EDGES.get(item.get('edge'),'')
    issue=item.get('issue')
    if issue=='blur':return 'blur','停稳并检查光线'
    if kind=='glass' or issue=='glare':return 'glass','避反光，侧拍实体边框'
    if issue=='blocked':return 'block','绕开遮挡，复拍'+name
    if kind in NAMES:
        return kind,('补拍'+name+edge if issue!='clear' else '横移，复核'+name)
    return 'uncertain','换个角度复查边界'

def _valid(seq):
    return all(isinstance(v,(int,float)) and isfinite(v) for v in seq)

def _xy(seq):
    return [round(float(v),3) for v in seq]

def snapshot(guide):
    """Read on the guide/UI thread after feed. Returned lists own all their data."""
    mode=getattr(guide,'mode','等待')
    state=getattr(guide,'state64','INIT')
    cov=getattr(guide,'coverage',None)
    imu=getattr(guide,'imu_cov',None)
    check=getattr(guide,'check',None)
    now=getattr(guide,'last_sample',-1.)
    lost=getattr(guide,'pose_lost',None) is not None or state in ('LOST','PLACE')
    laser=bool(getattr(guide,'laser',False))
    def fresh(c):
        t=getattr(c,'_t',None)
        return t is not None and 0<=now-t<=.6
    tracking=(mode=='VIO' and state in ('TRACK','RELOC','LOCAL') and not lost and fresh(cov))
    source=cov if tracking else imu if mode=='IMU' and fresh(imu) else None
    headings=sorted(getattr(source,'_seen',()))
    yaw=getattr(source,'_yaw',None)
    if yaw is not None and not _valid([yaw]):yaw=None
    count=len(headings)
    hits=int(getattr(cov,'_hits',0)) if tracking and laser else 0
    lines=[]
    faces=[]
    pts=[]
    pose=None
    if hits:
        runs=list(cov._runs)
        tail=_support(cov._active)
        if tail:runs.append(tail)
        # Facing sides must differ by at least 50 degrees. Repeating a scan
        # along one wall should not fill the progress bar.
        for a,b,c,d,u,v in runs:
            if not _valid([a,b,c,d,u,v]):continue
            lines.append(_xy([a,b,c,d]))
            if all(u*x+v*y<.643 for x,y in faces):faces.append((u,v))
        # Coverage stores finite points rounded to millimetres. Copy only visible dots.
        pts=list(cov._xy)
        pose=_xy([cov._x,cov._y,yaw]) if yaw is not None else None
    outline=bool(lines and pose is not None)
    view='outline' if outline else ('heading' if headings else 'waiting')
    if not outline:pose=None
    holes=getattr(check,'holes',())
    gap_rows=[_xy(row[:5]) for row in holes if len(row)>=5 and _valid(row[:5])] if outline else []
    items=check.items() if check else []
    verified=sum(i['status']=='closed' for i in items)
    pending_items=[i for i in items if i['status']!='closed']
    archived=int(getattr(guide,'archived_pending',0))
    split=int(getattr(guide,'epoch_changes',0))
    errors=int(getattr(guide,'errors',0))
    discarded=int(getattr(guide,'map_discarded',0))
    received=int(getattr(guide,'active_received',0))
    waiting=bool(getattr(guide,'pending',False))
    notes=len(getattr(check,'notes',()))
    pending=len(pending_items)+len(holes)+notes+archived+int(getattr(check,'lost',0))
    ai=getattr(guide,'ai68',{}) or {}
    quality=ai.get('complete','unknown') if received and ai.get('confidence',0)>=.68 else 'unknown'
    if quality not in ('yes','partial') or (quality=='yes' and ai.get('issue')!='clear'):quality='unknown'
    room=getattr(guide,'room68','待辨认')
    if room not in ROOMS:room='待辨认'
    # Repeated points belong to a single 25 cm cell. Use a bounded rolling
    # window and drop the geometry score entirely while pose is unavailable.
    spread=len({(int(x//.25),int(y//.25)) for x,y in pts})
    local_ok=outline and not (pending or split or errors or discarded or waiting)
    parts=dict(heading=count*2,spread=min(15,spread),walls=min(4,len(faces))*9,
               ai=min(3,received)*4 if outline and quality=='yes' else 0,
               review=12 if local_ok and verified and quality=='yes' else 0)
    # Only ask for a turn inside the active frame.
    tasks=[]
    def add(cue,reason):
        if not any(msg==reason for _,msg in tasks):tasks.append((cue,reason))
    if lost:add('hold','停稳，等待定位恢复')
    if split or archived:add('uncertain','复拍前后段重叠位置')
    if not laser:add('uncertain','无光试拍，正式采集需三路')
    elif not tracking:add('hold','等待定位，保持画面清晰')
    if outline and gap_rows:
        x,y=pose[:2]
        mx,my=min(gap_rows,key=lambda h:hypot(h[0]-x,h[1]-y))[:2]
        turn=_turn(atan2(my-y,mx-x),yaw)
        if abs(turn)<.28:add('wall','正前方疑似空档，请核对')
        elif turn>0:add('wall_left','向左复查疑似空档')
        else:add('wall_right','向右复查疑似空档')
    # Keep past defects in the queue, but prefer unresolved high-impact ones.
    priority=ai.get('priority')
    def rank(i):
        return (i['status']!='open',i['issue']=='clear',
                i['kind']!=priority,i['kind'] not in ('door','window','glass'))
    for row in sorted(pending_items,key=rank):
        add(*_quality(row))
    if quality=='partial' and not pending_items:add(*_quality(ai))
    if notes:add('uncertain','换个角度复查模糊目标')
    if laser and tracking and not outline:add('wall','缓慢平移，补拍连续墙段')
    if source is not None and count<12 and yaw is not None:
        target=source._unseen()
        if target is not None:
            if _turn(target,yaw)>0:add('left','向左补拍未看方向')
            else:add('right','向右补拍未看方向')
    if outline and len(faces)<4:add('corner','横移补拍墙角和对面')
    if errors or discarded:add('uncertain','面壁复核不全，请复查')
    if waiting:add('hold','等待面壁复核')
    if not received:add('uncertain','无本段 AI 结论，需人工复核')
    elif quality!='yes' and not pending_items:add('uncertain','换视角复查构件边界')
    if not tasks and not parts['review']:add('uncertain','缺少复拍证据，请复核')
    if not outline:status='仅方向' if headings else '等待定位'
    elif pending or holes or quality=='partial':status='建议补拍'
    elif tasks:status='仍需复核'
    else:status='已查项通过'
    cue,reason=tasks[0] if tasks else ('ok','仅本段已查项通过')
    geom=dict(pose=pose,lines=lines if outline else [],points=[p[:] for p in pts[-48:]] if outline else [],
              gaps=gap_rows,headings=headings,yaw=round(yaw,4) if yaw is not None else None)
    return dict(version='P6.9',epoch=int(getattr(guide,'epoch',0)),room=room,mode=view,
                score=sum(parts.values()),parts=parts,status=status,cue=cue,reason=reason,
                todo=[m for _,m in tasks],sectors=count,hits=hits,segments=len(lines),
                holes=len(holes),verified=verified,pending=pending,geometry=geom,ai_view=quality,
                received=received,archived=archived,faces=len(faces),metric_verified=False)

def draw(hud,rect,snapshot,palette,label):
    """Render to Maix; caller supplies draw_centered_text and the existing palette."""
    x,y,w,h=rect
    if w<120 or h<102:return
    bg,border,white,gray,cyan,yellow,green,red,dark=palette
    s=snapshot
    g=s.get('geometry')
    large=w>=470 and h>=194
    mw=int(w*.49) if large else w
    outline=s['mode']=='outline'
    def line(x1,y1,x2,y2,color,t=1):
        hud.draw_line(round(x1),round(y1),round(x2),round(y2),color,thickness=t)
    hud.draw_rect(x,y,w,h,dark,thickness=-1)
    hud.draw_rect(x,y,w,h,border,thickness=1)
    if not g:
        label(hud,rect,'预览暂不可用',gray,scale=.75)
        return
    if large:
        top='局部轮廓  ·  非尺寸图' if outline else '方向覆盖  ·  无有效轮廓'
        bottom='青线为观测边界，黄色为疑点' if outline else '青色为已看方向，灰色为未看'
    else:
        top=s['room']+'  ·  '+str(s['score'])+'分'
        bottom=('观测边 %d  疑点 %d'%(s['segments'],s['holes']) if outline else
                '仅朝向 %d/12'%s['sectors'] if s['mode']=='heading' else '等待定位')
    label(hud,(x+1,y+1,mw-2,25),top,white,scale=.75)
    label(hud,(x+1,y+h-26,mw-2,25),bottom,yellow if s['holes'] else gray,scale=.7)
    l=x+14;u=y+33;r=x+mw-14;b=y+h-33
    cx=(l+r)/2;cy=(u+b)/2
    def arrow(px,py,yaw,size):
        dx,dy=cos(yaw),-sin(yaw)
        line(px-dx*size*.35,py-dy*size*.35,px+dx*size,py+dy*size,white,2)
        for sign in (-1,1):
            line(px+dx*size,py+dy*size,
                 px+size*(.41*dx+sign*.38*dy),py+size*(.41*dy-sign*.38*dx),green,2)
    if outline:
        px,py,yaw=g['pose']
        points=[(px,py)]+[(v[i],v[i+1]) for v in g['lines'] for i in (0,2)]
        points += [(mx+a*d*length,my+c*d*length) for mx,my,a,c,length in g['gaps'] for d in (-.5,.5)]
        xs,ys=zip(*points)
        sx,sy=(min(xs)+max(xs))/2,(min(ys)+max(ys))/2
        scale=min((r-l)/max(1.,max(xs)-min(xs)),(b-u)/max(1.,max(ys)-min(ys)))
        def xy(a,c):return cx+(a-sx)*scale,cy-(c-sy)*scale
        if large:
            for a,c in g['points']:
                dx,dy=xy(a,c)
                if l<=dx<=r and u<=dy<=b:hud.draw_rect(round(dx),round(dy),2,2,gray,thickness=-1)
        for a,c,d,e in g['lines']:line(*xy(a,c),*xy(d,e),cyan,3 if large else 2)
        for a,c,_,_,_ in g['gaps']:
            dx,dy=xy(a,c)
            line(dx-3,dy-3,dx+3,dy+3,yellow,2)
            line(dx-3,dy+3,dx+3,dy-3,yellow,2)
        arrow(*xy(px,py),yaw,10 if large else 8)
    else:
        radius=min((r-l)/2,(b-u)/2)
        for i,(dx,dy) in enumerate(RING):
            line(cx+.68*radius*dx,cy+.68*radius*dy,cx+radius*dx,cy+radius*dy,
                 cyan if i in g['headings'] else gray,4 if large else 3)
        if g['yaw'] is not None:arrow(cx,cy,g['yaw'],min(25,radius*.49))
    if not large:return
    x2=x+mw+5
    span=w-mw-12
    line(x2-4,y+10,x2-4,y+h-10,border)
    def row(mid,text,color,sz):
        label(hud,(x2,y+round(mid*h)-13,span,26),text,color,scale=sz)
    row(.085,s['room']+'  ·  '+s['status'],white,.88)
    row(.227,'采集评分 %d 分  ·  提示 %d 项'%(s['score'],len(s['todo'])),cyan,.8)
    line(x2+12,y+h*.31,x2+span-12,y+h*.31,border,4)
    if s['score']:line(x2+12,y+h*.31,x2+12+(span-24)*s['score']/100,y+h*.31,cyan,4)
    row(.424,'朝向 %d/12   边界 %d   空档 %d'%(s['sectors'],s['segments'],s['holes']),white,.75)
    row(.554,'本段 AI %d 次   复拍通过 %d 项'%(s['received'],s['verified']),white,.75)
    row(.705,s['reason'],yellow if s['todo'] else green,.81)
    row(.828,s['todo'][1] if len(s['todo'])>1 else '查看补扫清单',gray,.72)
    row(.942,'评分不代表全屋覆盖率',gray,.67)



