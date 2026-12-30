"""Local-only frame association. Never transmit the poses or metric values."""
from math import atan2,hypot,cos,sin,isfinite,degrees
from spatial63 import Spatial

CN={'wall':'墙段','corner':'墙角','door':'门框','window':'窗框','glass':'玻璃'}
EDGES={'left':'左边','right':'右边','top':'上沿','bottom':'下沿','multiple':'多边','none':'外沿'}
WHY={'blocked':'被遮挡','blur':'画面模糊','glare':'注意反光','unknown':'证据不足','clear':'另取视角核对'}
def align(vio,frame_ns,calib):
    if not (vio and frame_ns and calib and hasattr(vio,'poses63')):
        return None
    with vio._lock:
        poses=list(vio.poses63)
        ranges=list(vio.ranges63)
    if not poses:
        return None
    ts,p,R,warn,epoch=min(poses,key=lambda q:abs(q[0]-frame_ns))
    if warn or abs(ts-frame_ns)>90_000_000 or abs(R[2][2])>.46 or abs(R[2][0])>.36:
        return None
    x,y=p[:2]
    yaw=atan2(R[1][2],R[0][2])
    if not all(map(isfinite,(x,y,yaw))): return None
    out=dict(x=x,y=y,yaw=yaw,fx=calib['fx']/640,cx=calib['cx']/640,epoch=epoch,
             dt_ms=round((ts-frame_ns)*1e-6,2),hit=None)
    # 104ms is the historical L1 arrival offset estimate, not a device timestamp.
    # Only use a stable, unique, near-horizontal cluster around the frame.
    around={t:mm for t,mm in ranges if abs(t-104_000_000-frame_ns)<135_000_000 and 300<=mm<=12000}
    if len(around)>=3:
        best=min(around,key=lambda t:abs(t-104_000_000-frame_ns))
        mm=around[best]
        if abs(best-104_000_000-frame_ns)<=65_000_000 and max(around.values())-min(around.values())<max(65,.03*mm):
            pc=[a+mm*.001*u for a,u in zip(vio.p0_c,vio.u_c)]
            off=[sum(u*v for u,v in zip(row,pc)) for row in R]
            if abs(off[2])<.30*mm*.001:
                out['hit']=[x+off[0],y+off[1]]
    return out

class Checklist:
    def __init__(self):
        self.ledger=Spatial()
        self.history=[]
        self.epoch=None
        self.last_vio=None
        self.notes=[]
        self.mode='等待'
        self.gap=None
        self.holes=[]
        self.filled=0
        self.lost=0
    def update(self,t,mode,view):
        self.mode=mode
        if mode!='VIO':return
        if self.last_vio and view['hits']<self.last_vio['hits']:
            self.lost+=len(self.holes)
            self.holes=[]
        self.last_vio=view
        target=view['target_yaw']
        if target is not None and view.get('anchor'):
            x,y,u,v,width=view['anchor']
            if len(self.holes)<12 and not any(hypot(x-h[0],y-h[1])<.48*max(width,h[4]) for h in self.holes):
                self.holes.append([x,y,u,v,width,round(degrees(target)),view['hits']])
        for h in list(self.holes):
            x,y,u,v,width,_,n=h
            if view['hits']-n<4: continue
            along=sorted((a-x)*u+(b-y)*v for a,b in view['points']
                         if abs((a-x)*v-(b-y)*u)<.085 and abs((a-x)*u+(b-y)*v)<width/2)
            samples=[-width/2]+along+[width/2]
            if len(along)>=4 and max(b-a for a,b in zip(samples,samples[1:]))<=.28:
                self.holes.remove(h)
                self.filled+=1
        self.gap=self.holes[0][5] if self.holes else None
        # A lack of current evidence must never erase a prior gap.
    def items(self):
        return self.history+self.ledger.items()
    def count(self):
        return sum(a['status']!='closed' for a in self.items())+len(self.notes)+int(self.gap is not None)
    def resolved(self,seq):
        return any(a['status']=='closed' and seq in a['seqs'] for a in self.items())
    def observe(self,seq,t,d,pose):
        if pose:
            epoch=pose['epoch']
            if self.epoch is not None and self.epoch!=epoch:
                self.history+=self.ledger.items()
                self.ledger=Spatial()
            self.epoch=epoch
        a=self.ledger.observe(seq,t,d['target'],d['issue'],d['edge'],d['confidence'],pose,d.get('bbox'))
        if not a:
            self.notes.append('帧%d  未辨清构件，另取视角'%seq)
            return
        if self.history:
            a['id']='R%d-%s'%(self.epoch,a['id'])
        return a
    def rows(self,received,pending,requested,errors,limit,laser=True):
        rows=[]
        groups={}
        for a in sorted(self.items(), key=lambda a:a['status']!='open'):
            if a['status']=='closed': continue
            tag='待补' if a['status']=='open' else '待核'
            why=WHY.get(a['issue'],EDGES[a['edge']]+'不全')
            if a['kind']=='glass': why='仅核对边框'
            if a['status']=='review' and a['xy'] is None:
                groups.setdefault((a['kind'],why),[]).append(a['seqs'][0])
                continue
            loc='无定位'
            if a['xy'] is not None:
                loc='参考点' if a['source']=='triangulated' else '单点参考'
            elif a['yaw'] is not None:
                loc='方位约%+d°'%round(degrees(a['yaw']))
            rows.append(f"{tag}  {CN[a['kind']]}  {why}  ·  {loc}  #{a['seqs'][0]}")
        for (kind,why),seqs in groups.items():
            rows.append(f'待核  {CN[kind]}  {why}  ·  {len(seqs)}帧，未定位  #{seqs[0]}')
        rows.extend(self.notes)
        if self.mode!='VIO' and self.last_vio:
            rows.append('仅有历史定位，暂不判定当前覆盖')
        elif not self.last_vio:
            rows.append('定位未就绪，无法核对墙体空间位置')
        else:
            if self.lost:
                rows.append('定位变化前有 %d 个墙段空档待复核'%self.lost)
            for h in self.holes:
                rows.append('疑似墙段空档  初始方位约%+d°，检查遮挡'%h[5])
            if self.last_vio['sectors']<12:
                rows.append('尚有 %d 个朝向未观察，不等同于缺墙'%(12-self.last_vio['sectors']))
            if laser and not self.last_vio['segments']:rows.append('缺少连续墙段，请检查测距与定位')
        if pending: rows.append('面壁复核仍在返回中')
        if not received: rows.append('尚无有效 AI 复核，不判定全屋完整')
        if errors: rows.append('有 %d 次面壁复核未完成'%errors)
        return rows
