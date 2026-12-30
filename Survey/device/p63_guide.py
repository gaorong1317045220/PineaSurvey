"""P6.9 MaixCAM2 coverage. Keep each local VIO coordinate frame separate."""
import json
import math
import os
import queue
import subprocess
import threading
import time
from pathlib import Path

from coverage63 import Coverage
import p63_map
import assistant68 as ai
from field67 import issue, HINTS

ROOT = Path(__file__).resolve().parent
from closure63 import Checklist, align
MAX_CALLS = 8
STATES = {'INIT':'准备定位','TRACK':'跟踪','LOST':'定位丢失','PLACE':'地点候选',
          'LOCAL':'分段定位','RELOC':'已重定位'}
LABELS = {
    'list':'检查清单，补扫或保存','closed':'复拍通过复核','uncertain':'换角度复查','scan_end':'请核对后保存',
    'hold':'保持静止，等待定位', 'slow':'放慢，回到纹理区', 'left':'向左补拍未看方向',
    'right':'向右补拍未看方向', 'wall_left':'复查左侧墙段空档', 'wall_right':'复查右侧墙段空档',
    'wall':'补扫整段墙面和墙角', 'door':'补拍完整门框', 'window':'补拍窗框四角',
    'glass':'避反光，补拍玻璃边框', 'corner':'补拍墙角和相邻墙面', 'block':'换角度绕开遮挡',
    'blur':'停稳并检查光线', 'edge':'补拍画面边缘', 'level':'保持水平慢扫', 'ok':'慢移，保持画面重叠'}
EDGE = {'top':'上沿','bottom':'下沿','left':'左边','right':'右边'}
def delta(a,b):
    return (a-b+math.pi)%(2*math.pi)-math.pi

def action(d):
    if d.get('confidence',0)<.68 or d.get('issue')=='unknown':
        return None
    obj,issue=d['target'],d['issue']
    if issue=='blur':
        return 'blur'
    if obj=='glass' or issue=='glare' and obj=='window':
        return 'glass'
    if issue=='clear':
        return 'ok'
    if issue in ('blocked','glare'):
        return 'block'
    return obj if obj in ('wall','window','door','corner') else 'edge'

def sample(vio, recent, now, last_id, epoch=None):
    """Latest causal VIO estimate plus time-gated consistent L1. Never use a fixed range."""
    if vio is None:
        return None
    with vio._lock:
        if epoch is not None and getattr(vio,'epoch63',0)!=epoch:
            return None
        if (getattr(vio,'state64','TRACK') not in ('TRACK','LOCAL','RELOC')
                or getattr(getattr(vio,'guard63',None),'lost_at',None) is not None):
            return None
        if not vio.initialized or vio.health_warn or not 0 <= now-vio.last_pose_wall <= .48:
            return None
        R,p,ident=vio.last_R_wc,vio.last_p_wc,vio.pose_count
        frame_ns=getattr(vio,'last_frame_ns63',None)
        stamp=frame_ns*1e-9 if frame_ns is not None else vio.last_pose_wall
        if not 0<=now-stamp<=.48:return None
    if not all(math.isfinite(v) for v in (*p, *R[0], *R[1], *R[2])) or abs(R[2][2])>.84:
        return None
    yaw=math.atan2(R[1][2],R[0][2])
    hit=(None,None)
    # Arrival time is only a display-time proxy. Delay estimate is never written to raw PVIO.
    if ident != last_id and len(recent)>=3:
        a,b,c=recent[-3:]
        mm=c[2]
        if (0<=now-c[0]<.15 and abs((c[0]-.104)-stamp)<.19 and a[0]<=b[0]<=c[0] and c[0]-a[0]<.22
            and 300<=mm<=12000 and max(abs(mm-a[2]),abs(mm-b[2]))<max(70,mm*.035)):
            pc=[o+mm*.001*u for o,u in zip(vio.p0_c,vio.u_c)]
            q=[sum(u*v for u,v in zip(row,pc)) for row in R]
            if abs(q[2])<=.32*mm*.001:
                hit=(p[0]+q[0],p[1]+q[1])
    return (ident,p[0],p[1],yaw,*hit)

def atomic(path,data):
    path=Path(path)
    tmp=path.with_suffix('.tmp')
    tmp.write_text(json.dumps(data,ensure_ascii=False,allow_nan=False), encoding='utf8')
    os.replace(tmp,path)

def status(**data):
    try:
        atomic('/run/pinecam68.json',dict(version='P6.9',pid=os.getpid(),time=time.time(),**data))
    except OSError:
        pass

class Guide:
    def __init__(self, directory, cloud, laser, on_opening, start=None,calib=None,limit=MAX_CALLS):
        self.dir=Path(directory)
        self.start=time.monotonic() if start is None else start
        self.fp=(self.dir/'coverage_p63.jsonl').open('x',encoding='utf-8',buffering=1)
        self.laser=laser
        self.on_opening=on_opening
        self.cloud=cloud
        self.closed=False
        self.cancel=threading.Event()
        self.net=queue.SimpleQueue()
        self.pending=False
        self.requested=self.received=self.errors=0
        self.error_streak=0
        self.last_req=-100
        self.req_yaw=None
        self.next_due=3.2
        self.busy=False
        self.voices=0
        self.finished=0
        self.player=None
        self.last_voice=-100
        self.last_by_id={}
        self.waiting=None
        self.text='准备定位'
        self.origin='本地'
        self.ai_note=''
        self.coverage=Coverage()
        self.imu_cov=Coverage()
        self.view=self.coverage.snapshot(0)
        self.mode='等待'
        self.turn=None
        self.last_pose=-1
        self.last_sample=-1
        self.last_status=-2
        self.last_laser=-1
        self.has_range=False
        self.last_ok=-1
        self.yaw=None
        self.targets=[]
        self.announced=[]
        self.count=0
        self.last_open=-100
        self.limit=max(0,min(limit,48))
        self.reserve=min(3,self.limit//2)
        self.revisiting=False
        self.pose_lost=None
        self.check=Checklist()
        self.calib=calib
        self.vio=None
        self.epoch=0
        self.state64='INIT'
        self.last_recovery_cue=-1
        self.epoch_changes=0
        self.epoch_start=None
        self.archived_pending=self.archived_verified=0
        self.active_received=self.map_discarded=0
        self.frame_ns=None
        self.review=False
        self.offered=False
        self.closed_spoken=set()
        self.rooms68=ai.RoomLedger()
        self.room68='待辨认';self.ai68={};self.marks68=[]
        self.progress68=None;self.progress_frame=-100
        self.review_snapshot68=None
        self.focus68='survey';self.focus_until=-1
        self.mute68=False;self.last_ai68=-100
        self.log(0,'start',version='P6.9',laser=laser,cloud=cloud,limit=self.limit,model=p63_map.MODEL)
        self.say(0,'hold','本地')
    def log(self,t,event,**data):
        if not self.closed:
            data.update(t=round(t,3),event=event,epoch63=self.epoch,state64=self.state64)
            self.fp.write(json.dumps(data,ensure_ascii=False)+'\n')
    def _split(self,t,epoch):
        # Archive the previous evidence in its own coordinates. Keep the cloud
        # budget, privacy switch and pending flag for the entire recording.
        items=self.check.items()
        pending=(sum(q['status']!='closed' for q in items)+len(self.check.holes)
                 +self.check.lost+len(self.check.notes))
        self.log(t,'epoch_end',next_epoch=epoch,tracks=items,holes=self.check.holes,
                 notes=self.check.notes,candidates=self.targets,pending=pending,
                 verified=len(self.closed_spoken),filled=self.check.filled,
                 geometry=self.coverage.snapshot(t))
        self.archived_pending+=pending
        self.archived_verified+=len(self.closed_spoken)
        self.active_received=0
        self.epoch_changes+=1
        self.rooms68.reset()
        self.room68='待辨认';self.ai68={};self.progress68=None
        self.focus68='survey';self.focus_until=-1
        self.epoch=epoch
        self.epoch_start=self.start+t
        self.check=Checklist()
        self.coverage=Coverage()
        self.imu_cov=Coverage()
        self.view=self.coverage.snapshot(t)
        self.targets.clear()
        self.announced.clear()
        self.closed_spoken.clear()
        self.req_yaw=self.frame_ns=self.waiting=self.turn=self.yaw=None
        self.last_pose=self.last_laser=self.last_ok=-1
        self.has_range=False
        self.mode='等待'
        self.text='请停稳，缓慢横移'
        self.origin='定位'
        self.ai_note=''
        if self.player and not self.review and self.player.poll() is None:
            try:
                self.player.terminate()
            except OSError:
                pass
    def _sync_epoch(self,t):
        vio=self.vio
        if vio is None:
            return
        with vio._lock:
            epoch=getattr(vio,'epoch63',0)
            lost=getattr(getattr(vio,'guard63',None),'lost_at',None)
            state=getattr(vio,'state64','TRACK' if getattr(vio,'initialized',False) else 'INIT')
        if self.epoch!=epoch:
            self._split(t,epoch)
        if state!=self.state64:
            self.state64=state
            self.log(t,'vio_state')
        if lost is not None and self.pose_lost is None:
            self.pose_lost=round(lost,3) if math.isfinite(lost) else round(t,3)
            self.log(t,'pose_rejected',since=self.pose_lost)
            self.targets.clear()
            self.waiting=None
        elif lost is None and self.pose_lost is not None and state in ('TRACK','LOCAL','RELOC'):
            self.pose_lost=None
            self.log(t,'pose_recovered')
            self.text='慢移，保持画面重叠'
    def _lost(self):
        return self.pose_lost is not None or self.state64 in ('LOST','PLACE')
    def _current(self,epoch):
        # The guide runs on the UI thread. A delayed network worker may wake
        # before the next feed() has seen a VIO reset, so check the VIO itself.
        if epoch!=self.epoch or self._lost() or self.cancel.is_set():
            return False
        vio=self.vio
        if vio is None:
            return True
        with vio._lock:
            return (getattr(vio,'epoch63',0)==epoch and
                    getattr(vio,'state64',None) not in ('LOST','PLACE') and
                    getattr(getattr(vio,'guard63',None),'lost_at',None) is None)
    def set_measuring_busy(self,v):
        self.busy=v
    def privacy_off(self):
        self.cancel.set()
        self.cloud=False
        self.waiting=None
        self.ai_note='已停发'
        self.log(time.monotonic()-self.start,'map_off')
    def resume_cloud(self,t):
        if self.closed or self.cloud:return
        self.cancel=threading.Event()
        self.cloud=True
        self._resumed_at=t
        self.error_streak=0
        self.next_due=t+.5
        self.log(t,'map_on')
    def current_hint(self,t):
        if self.cloud and self.ai68 and 0<=t-self.last_ai68<6:
            key=ai.cue(self.ai68,action(self.ai68))
            if key in LABELS:
                edge=EDGE.get(self.ai68.get('edge',''),'')
                return '面壁   ·   '+LABELS[key]+('   ·   '+edge if edge else '')
        return ''
    def say(self,t,name,origin,edge='none'):
        if self.mute68 or self.closed or name not in LABELS or t-self.last_by_id.get(name,-100)<15:
            return
        if self.player or t-self.last_voice<5.0:
            if origin=='面壁':
                self.waiting=(t,name,edge,self.yaw,self.mode)
            return
        self.last_by_id[name]=self.last_voice=t
        self.text=LABELS[name]+(' · '+EDGE[edge] if edge in EDGE else '')
        self.origin=origin
        self.voices+=1
        self.log(t,'cue',cue=name,source=origin,text=self.text)
        try:
            self.player=subprocess.Popen(['aplay','-q','-D','plughw:0,1',str(ROOT/'voice'/(name+'.wav'))],
                stdin=subprocess.DEVNULL,stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
        except OSError:
            self.log(t,'voice_error',cue=name)
    def poll_player(self,t,stop=False):
        if self.player is None:
            return
        code=self.player.poll()
        if code is None and (stop or t-self.last_voice>7):
            self.player.terminate()
            try:
                code=self.player.wait(timeout=.25)
            except subprocess.TimeoutExpired:
                self.player.kill()
                code=self.player.wait()
        if code is not None:
            self.finished+=int(code==0)
            self.log(t,'voice_end',rc=code)
            self.player=None
    def request(self,t,jpg,seq,ts_ns):
        state={'gap':self.view['gap_m'] is not None,'unseen':self.view['sectors']<12}
        focus=self.focus68 if t<=self.focus_until else 'survey'
        if focus in ('door','window') and not ai.same_view(getattr(self,'focus_pose68',None),self):
            focus='survey'
        state['focus']=focus
        self.focus68='survey';self.focus_until=-1
        self.last_req=t
        self.req_yaw=self.yaw
        self.next_due=t+(12.0 if self.limit>8 else 7.0)
        self.frame_ns=ts_ns
        self.requested+=1
        self.pending=True
        self.log(t,'map_attempt',seq=seq,ts_ns=ts_ns,number=self.requested,state=state)
        pose=self.yaw,self.mode,self.epoch,ts_ns
        token=self.cancel
        def work():
            try:
                result=({'error':'cancelled'} if not self._current(pose[2])
                        else p63_map.ask(jpg,state,token))
            except Exception as e:
                result={'error':type(e).__name__}
            self.net.put((t,seq,pose,result))
        threading.Thread(target=work,daemon=True).start()
    def fetch(self,t):
        if self.net.empty():
            return
        stamp,seq,pose,d=self.net.get_nowait()
        yaw,mode=pose[:2]
        # P6.3 replay fixtures predate epoch and frame timestamps in the reply.
        epoch,frame_ns=pose[2:] if len(pose)==4 else (0,self.frame_ns)
        self.pending=False
        if not self.cloud or self.closed or stamp<getattr(self,'_resumed_at',-1):
            return
        if 'error' in d and d['error']!='cancelled':
            self.errors+=1
            self.error_streak+=1
            self.ai_note='网络或格式异常'
            self.log(t,'map_fail',error=d['error'],seq=seq)
            if d['error'] in ('http_401','http_403','http_429') or self.error_streak>=2:
                self.privacy_off()
            return
        if 'error' not in d:self.error_streak=0
        position=align(self.vio,frame_ns,self.calib) if mode=='VIO' and epoch==self.epoch else None
        # A worker may restart between sampling, alignment and network delivery.
        self._sync_epoch(t)
        if (epoch!=self.epoch or self._lost() or 'error' in d
                or (position and position['epoch']!=epoch)):
            self.map_discarded+=1
            self.log(t,'map_discarded',seq=seq,source_epoch=epoch,reason='pose_invalidated')
            return
        self.received+=1
        self.active_received+=1
        name=ai.cue(d,action(d))
        self.room68=self.rooms68.add(seq,d,stamp,self.epoch)
        self.progress68=None
        self.log(t,'scene',seq=seq,room=self.room68,candidate=self.rooms68.pending,
                 local_view=d.get('complete','unknown'),priority=d.get('priority','uncertain'))
        aligned=self.mode==mode and yaw is not None and self.yaw is not None and abs(delta(yaw,self.yaw))<.53
        fresh=t-stamp<=6 and (aligned or (t-stamp<=2.5 and yaw is None and self.yaw is None))
        self.ai68=d.copy() if fresh else {}
        self.last_ai68=t if fresh else -100
        self.ai_note='待复查' if not fresh else '已复核'
        item=self.check.observe(seq,stamp,d,position)
        self.log(t,'map_response',seq=seq,latency_s=round(t-stamp,2),fresh=fresh,decision=name,
                 pose=position,match=item,**d)
        if item and item['status']=='closed' and item['id'] not in self.closed_spoken:
            self.closed_spoken.add(item['id'])
            self.log(t,'verified',target_id=item['id'],seqs=item['seqs'])
            if not self.review:
                self.say(t,'closed','面壁')
            self.waiting=None
            return
        if d['confidence']>=.68 and d['issue'] not in ('unknown','blur'):
            obj=d['target']
            # An unresolved observation may only be re-prompted in its original frame of reference.
            if obj in ('door','window','wall','corner','glass') and d['issue']!='clear':
                self.targets.append(dict(seq=seq,target=obj,issue=d['issue'],edge=d['edge'],mode=mode,
                                     yaw=yaw,seen=stamp,recheck=False))
        if fresh and not self.busy and not self.review:
            self.say(t,name,'面壁',d['edge'])
            if (self.laser and aligned and d['target'] in ('door','window') and d['confidence']>=.86
                and d['issue']=='clear' and self.has_range and t-self.last_open>16 and self._current(epoch)):
                self.last_open=t
                self.on_opening(d['target'],'MAP '+str(seq)+' 仅候选，核实实体框后点射')
    def feed(self,now,seq,ts_ns,jpg,vio,recent,imu_forward):
        if self.closed:
            return
        t=now-self.start
        self.count+=1
        self.vio=vio
        self._sync_epoch(t)
        if t-self.last_sample<.092:
            return
        self.last_sample=t
        self.poll_player(t)
        if self.epoch_start is not None:
            # Reject a delayed L1 return whose measurement may predate the split.
            recent=[q for q in recent if q[0]-.104>=self.epoch_start]
        self.has_range=bool(recent and 0<=now-recent[-1][0]<.2 and 300<recent[-1][2]<12000)
        fallback=imu_forward is not None and abs(imu_forward[2])<.84 and t>.8
        if fallback:
            ayaw=math.atan2(imu_forward[1],imu_forward[0])
            self.imu_cov.add(t,0,0,ayaw)
        p=(sample(vio,recent,now,self.last_pose,self.epoch)
           if not self._lost() and self.state64!='INIT' else None)
        if p:
            i,x,y,self.yaw,hx,hy=p
            if i!=self.last_pose:
                if hx is not None and self.last_laser!=recent[-1][1]:
                    self.coverage.add(t,x,y,self.yaw,hx,hy)
                    self.last_laser=recent[-1][1]
                else:
                    self.coverage.add(t,x,y,self.yaw)
                self.last_pose=i
            self.mode='VIO'
            self.last_ok=t
        elif fallback:
            self.mode='IMU'
            self.yaw=ayaw
        else:
            self.mode='等待'
            self.yaw=None
        self.view=(self.imu_cov if self.mode=='IMU' else self.coverage).snapshot(t)
        self.check.update(t,self.mode,self.view)
        if self.ai68 and t-self.last_ai68>12:
            self.ai68={};self.progress68=None
        self.fetch(t)
        if self.review:
            return
        if self._lost():
            if not self.busy and not self.player and t-self.last_voice>=5 and self.last_recovery_cue!=self.epoch:
                self.say(t,'hold','定位')
                if self.last_voice==t:self.last_recovery_cue=self.epoch
            return
        if issue(self.vio)=='pressure' and (self.mode!='VIO' or
                getattr(self.vio,'last_in',0)-getattr(self.vio,'last_frame_ns63',0)>260000000):return
        budget=self.limit if self.revisiting or self.focus_until>=t else self.limit-self.reserve
        if self.cloud and not self.pending and not self.busy and not self.mute68 and self.requested<budget:
            novel=self.yaw is not None and self.req_yaw is not None and abs(delta(self.yaw,self.req_yaw))>.62
            if (self.calib is None or self.mode=='VIO' or t>=8) and (t>=self.next_due or (novel and t-self.last_req>5.5)):
                self.request(t,jpg,seq,ts_ns)
        if self.waiting and t-self.last_voice>=5:
            sent,name,edge,yaw,coord=self.waiting
            self.waiting=None
            if (not self.busy and t-sent<5 and self.mode==coord and yaw is not None and
                self.yaw is not None and abs(delta(yaw,self.yaw))<.50):
                self.say(t,name,'面壁',edge)
        if not self.busy and not self.pending and t>=7 and t-self.last_voice>7 and self.waiting is None:
            self.local_hint(t)
        if t-self.last_status>=1:
            self.last_status=t
            self.log(t,'coverage',mode=self.mode,**{k:self.view[k] for k in ('sectors','hits','segments','gap_m')})
    def local_hint(self,t):
        info=ai.progress(self)
        if info.get('cue') in ('wall_left','wall_right','wall') and self.mode=='VIO' and self.view.get('target_yaw') is not None:
            self.say(t,info['cue'],'补扫')
            return
        if self.yaw is None:
            self.say(t,'level','本地')
            return
        for item in self.targets:
            if self.check.resolved(item['seq']):
                continue
            if (not item['recheck'] and t-item['seen']>=12 and item['mode']==self.mode and item['yaw'] is not None
                and abs(delta(item['yaw'],self.yaw))<.35 and item['seq'] not in self.announced):
                self.announced.append(item['seq'])
                self.say(t,item['target'],'复查',item['edge'])
                return
        target=self.view['target_yaw']
        if target is not None and self.mode=='VIO':
            turn=delta(target,self.yaw)
            self.say(t,('wall' if abs(turn)<.28 else 'wall_left' if turn>0 else 'wall_right'),'墙段')
        elif self.mode=='IMU' and t>=12 and t-self.last_ok>8 and t-self.last_by_id.get('ok',-50)>25:
            self.say(t,'ok','定位')
        elif self.view['unseen_yaw'] is not None:
            turn=delta(self.view['unseen_yaw'],self.yaw)
            if self.turn is None or abs(turn)<2.70:
                self.turn='left' if turn>0 else 'right'
            self.say(t,self.turn,'朝向')
        else:
            self.say(t,'ok','本地')
    def playing_hint(self):
        if self.origin=='面壁':head='面壁巡检'
        elif self.origin in ('朝向','墙段','补扫','定位','复查','清单'):head='本地'+self.origin
        else:head='本地引导'
        return head+'  ·  '+self.text
    def hud(self):
        badge='巡检开' if self.cloud else '本地'
        if self.pending and self.cloud: badge+='…'
        elif self.errors and self.received==0: badge+='异常'
        label=STATES.get(self.state64,self.mode)
        cause=issue(self.vio)
        tail=HINTS[cause][1] if cause else ('面壁  '+self.text if self.origin=='面壁' else self.text)
        if cause:label=HINTS[cause][0]
        return f"{label}   ·   方位 {self.view['sectors']}/12   ·   {badge}   ·   {tail}"
    def checklist(self):
        rows=self.check.rows(self.active_received,self.pending,self.requested,self.errors,self.limit,self.laser)
        if self.epoch_changes:
            rows.insert(0,'定位已分段，前段待核 %d 项，请补扫重叠区域'%self.archived_pending)
        if self._lost():
            detail=HINTS.get(issue(self.vio),HINTS['restart'])
            rows.insert(0,'定位中断 · '+detail[0]+'，请复核前后段')
        if self.map_discarded:
            rows.append('定位变化，%d 次面壁复核未采用'%self.map_discarded)
        return rows
    def offer(self,t):
        self._sync_epoch(t)
        self.review_snapshot68=ai.progress(self,True)
        self.review=True
        self.offered=True
        self.waiting=None
        self.poll_player(t,True)
        self.last_voice=-100
        rows=self.checklist()
        self.log(t,'review',rows=rows)
        self.say(t,'list' if rows else 'scan_end','清单')
    def resume(self,t):
        self.review_snapshot68=None
        self.review=False
        self.revisiting=True
        self.log(t,'resume')
        self.next_due=t+2.0
    def report(self):
        snap=ai.progress(self)
        return dict(room68=self.room68,progress68=snap.get('score'),verdict68=snap.get('status'),marks68=len(self.marks68),mode=self.mode,frames=self.count,cloud=self.cloud,requested=self.requested,pose_lost_s=self.pose_lost,
                    state64=self.state64,epoch63=self.epoch,epoch_changes=self.epoch_changes,
                    archived_pending=self.archived_pending,archived_verified=self.archived_verified,
                    map_discarded=self.map_discarded,active_received=self.active_received,
                    review=self.review,unresolved=len(self.checklist()),verified=len(self.closed_spoken),filled_gaps=self.check.filled,
                    received=self.received,errors=self.errors,voices=self.voices,played=self.finished,
                    sectors=self.view['sectors'],hits=self.coverage._hits if hasattr(self.coverage,'_hits') else self.view['hits'],
                    segments=self.view['segments'],gap_m=self.view['gap_m'],status=self.hud())
    def stop(self):
        if self.closed: return
        self.cancel.set()
        t=time.monotonic()-self.start
        self._sync_epoch(t)
        self.poll_player(t,True)
        snap=ai.progress(self,True)
        try:
            if self.review and self.review_snapshot68:
                snap=dict(snap,at_stop=self.review_snapshot68)
            # P7.2 dispatches on the assistant/outline file format. Record the
            # actual acquisition separately in those two backward-compatible files.
            schema=dict(version='P6.8',acquisition='P6.9',hardware='RM01_V3_R2',
                        laser_extrinsics_verified=False)
            extra=['新机头外参待核，轮廓仅供补扫，勿按图量尺寸。'] if self.laser else []
            ai.export(self.dir,'outline68.json',dict(snap,**schema,todo=extra+snap.get('todo',[])))
            ai.export(self.dir,'assistant68.json',dict(**schema,room=self.room68,
                 decisions=self.rooms68.history,marks=self.marks68,checks=extra+self.checklist(),summary=self.report()))
        except (ValueError,TypeError,OSError) as e:self.log(t,'assistant_write_error',error=type(e).__name__)
        self.log(t,'stop',**self.report())
        self.closed=True
        self.fp.close()
        atomic(self.dir/'coverage_p63.json',dict(version='P6.9',**self.report(),duration_s=round(t,2),
               candidates=self.targets,tracks=self.check.items(),checklist=self.checklist(),
               geometry=self.coverage.snapshot(t),notes='朝向不代表完整度。闭环仅说明局部复拍通过，空间点仅用于引导。'))
