"""Evidence and command policy, without device dependencies or arbitrary model actions."""
from collections import Counter,deque
from math import isfinite
import json,os
from pathlib import Path
ROOMS=dict(office='办公室',workshop='设备间',corridor='走廊',living='客厅',bedroom='卧室',
           kitchen='厨房',bathroom='卫生间',other='其他空间',unknown='待辨认')
PRIORITIES=('wall','corner','door','window','glass','block','blur','level','edge','ok','uncertain')
COMMANDS={'start':'开始测量','door':'标记这扇门','window':'标记这扇窗','check':'检查遗漏','outline':'查看轮廓','stop':'停止保存'}
FOCUS={'door':'复核画面内的房门，找出缺失的边。','window':'复核画面内的窗户，找出缺失的边。','check':'优先检查可见区域还有哪些边界需要复拍。','survey':'核查墙角和门窗，结合遮挡与反光决定补拍优先项。'}
def extras(d):
    out={}
    for k,opts in [('room',ROOMS),('priority',PRIORITIES),('complete',('yes','partial','unknown'))]:
        if isinstance(d.get(k),str) and d[k] in opts:out[k]=d[k]
    rc=d.get('room_confidence')
    if type(rc) in (int,float) and isfinite(rc) and 0<=rc<=1:out['room_confidence']=round(rc,3)
    # Visible completeness is never equivalent to a verified room boundary.
    if out.get('complete')=='yes' and (d.get('issue')!='clear' or d.get('target')=='other'):
        out['complete']='unknown'
    return out

def cue(d,default):
    if d.get('confidence',0)<.68 or d.get('issue')=='unknown':return default
    if d['issue']=='blur':return 'blur'
    if d['issue']=='glare':return 'glass' if d['target'] in ('glass','window') else 'block'
    if d['issue']=='blocked':return 'block'
    if d['issue']=='clear' and d.get('complete')!='partial':return default
    if d.get('priority') in (d.get('target'),'edge') and d.get('priority') in PRIORITIES:
        return d['priority']
    return default

class RoomLedger:
    def __init__(self):
        self.history=[]
        self.window=deque(maxlen=5)
        self.name='待辨认'
        self.pending=None
    def reset(self):
        self.window.clear()
        self.name='待辨认'
        self.pending=None
    def add(self,seq,d,stamp,epoch):
        kind=d.get('room','unknown')
        confidence=d.get('room_confidence',0.)
        if any(r['seq']==seq for r in self.window):return self.name
        if confidence<.66 or kind not in ROOMS or kind=='unknown':
            kind='unknown'
        rec=dict(seq=seq,sec=round(stamp,2),epoch=epoch,kind=kind,confidence=confidence)
        self.history.append(rec)
        self.window.append(rec)
        last=list(self.window)[-3:]
        counts=Counter(v['kind'] for v in last)
        if kind!='unknown' and counts[kind]>=2 and max(v['sec'] for v in last if v['kind']==kind)-min(v['sec'] for v in last if v['kind']==kind)>=1:
            self.name=ROOMS[kind];self.pending=None
        elif kind!='unknown' and ROOMS[kind]!=self.name:
            self.pending=ROOMS[kind]
        elif counts['unknown']>=2:self.name='待辨认';self.pending=None
        if kind!='unknown' and ROOMS[kind]==self.name:self.pending=None
        return self.name
def export(folder,name,obj):
    p=Path(folder)/name;tmp=p.with_suffix('.tmp')
    with tmp.open('w',encoding='utf-8') as f:
        json.dump(obj,f,ensure_ascii=False,allow_nan=False)
        f.flush();os.fsync(f.fileno())
    os.replace(tmp,p)

def command(action,recording,valid_session=True):
    if not valid_session:return 'expired'
    if action not in COMMANDS:return 'unknown'
    if action=='start':return 'already' if recording else 'prompt'
    if not recording:return 'idle'
    return action
def focus(g,action,t):
    if action not in ('door','window','check') or not g.cloud or g.requested>=g.limit or g.busy:return False
    g.focus68=action;g.focus_until=t+10.
    g.focus_pose68=(g.mode,g.yaw)
    g.next_due=min(g.next_due,max(g.last_req+3.,t))
    return True
def progress(g,force=False):
    from outline68 import snapshot
    if force or not g.progress68 or g.count-g.progress_frame>=12:
        try:
            g.progress68=snapshot(g);g.progress_frame=g.count
        except Exception as e:
            g.progress68=dict(mode='waiting',room=g.room68,score=0,reason='预览暂不可用',status='待核',cue='hold',todo=['查看采集记录'],error=type(e).__name__)
            g.progress_frame=g.count
    return g.progress68


def same_view(ref,g):
    if not ref or ref[0]!=g.mode or ref[1] is None or g.yaw is None:return False
    from math import pi
    return abs((ref[1]-g.yaw+pi)%(2*pi)-pi)<.40
