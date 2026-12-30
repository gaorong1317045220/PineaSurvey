"""No capture, speech, network or device commands. Cases are explicitly separated."""
import json,math,threading,tempfile,sys
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
import p63_guide as guide
from health63 import PoseGuard
from closure63 import Checklist
from coverage63 import Coverage

def simulate(kind,valid=True):
    with tempfile.TemporaryDirectory() as tmp, patch.object(guide.subprocess,'Popen') as proc, \
         patch.object(guide.p63_map,'ask',side_effect=RuntimeError('offline only')) as ask, patch.object(guide,'time') as clock:
        proc.return_value.poll.return_value=0
        g=guide.Guide(tmp,False,False,lambda *_:None,start=0.,calib={'cx':320,'fx':512})
        try:
            g.mode='VIO'
            g.check.update(0,'VIO',dict(target_yaw=None,hits=0,sectors=9,segments=0))
            def reply(seq,t,y,issue):
                clock.monotonic.return_value=t+1
                a=math.atan2(-y,3.)
                R=((math.sin(a),0,math.cos(a)),(-math.cos(a),0,math.sin(a)),(0,-1,0))
                g.vio=SimpleNamespace(_lock=threading.Lock(),poses63=[(t*1e9,(0,y,0),R,False,0)],ranges63=[])
                g.yaw=a
                g.frame_ns=int(t*1e9)
                box=[380,0,620,850] if issue=='cut' else [380,70,620,850]
                msg=dict(target=kind,issue=issue,edge='top' if issue=='cut' else 'none',confidence=.94,bbox=box)
                g.net.put((t,seq,(a,'VIO'),guide.p63_map.parse(json.dumps(msg))))
                g.cloud=True
                g.requested+=1
                g.poll_player(t+1)
                g.fetch(t+1)
                g.cloud=False
            reply(10,6,0.,'cut')
            g.offer(13)
            before=g.checklist()
            assert g.review and '待补' in before[0]
            g.resume(19)
            assert not g.review and g.revisiting
            reply(20,22,.54 if valid else 0.,'clear')
            assert not g.closed_spoken
            reply(30,31,-.60 if valid else 0.,'clear')
            g.offer(39)
            after=g.checklist()
            assert bool(g.closed_spoken)==valid
            assert all(e['status']=='closed' for e in g.check.items())==valid
            clock.monotonic.return_value=45
            g.stop()
            r=json.loads((Path(tmp)/'coverage_p63.json').read_text(encoding='utf8'))
            assert r['verified']==int(valid) and after==r['checklist']
            assert not ask.called
            return dict(kind=kind,baseline=valid,first=before,final=after,verified=r['verified'],
                        phases=['observe','review','resume','recheck_twice','review','save_readback'])
        finally:
            g.stop()
def gap_test():
    model=Coverage()
    check=Checklist()
    t=0
    def sweep(a,b):
        nonlocal t
        for i in range(11):
            t+=.1
            y=a+(b-a)*i/10
            model.add(t,0.,0.,math.atan2(y,3.),3.,y)
            check.update(t,'VIO',model.snapshot(t))
    sweep(-1.8,-.6)
    sweep(1.8,.6)
    assert len(check.holes)==1
    sweep(.5,-.5)
    assert not check.holes and check.filled==1
    return dict(original_gap_m=1.2,after_rescan=0,filled=check.filled)
def recorded(folder):
    # Never modify sessions. Consume receipts, not JPEGs, and recompute pose validity.
    check=Checklist()
    guard=PoseGuard()
    count=0
    track=folder/'vio_board_traj.txt'
    for row in track.read_text().splitlines():
        if not row or row.startswith('#'):continue
        t,x,y,z=map(float,row.split()[:4])
        guard.update(t-1700000000.,(x,y,z))
        count+=1
    events=[json.loads(row) for row in (folder/'coverage_p63.jsonl').read_text(encoding='utf8').splitlines()]
    attempts={q['seq']:q['t'] for q in events if q['event']=='map_attempt'}
    received=0
    for e in events:
        if e['event']=='coverage' and e['mode']=='VIO' and (guard.lost_at is None or e['t']<guard.lost_at):
            check.update(e['t'],'VIO',dict(e,target_yaw=None))
        if e['event']!='map_response':continue
        when=attempts[e['seq']]
        pose=e.get('pose')
        if guard.lost_at is not None and when>=guard.lost_at:pose=None
        check.observe(e['seq'],when,e,pose)
        received+=1
    if guard.lost_at is not None:check.mode='IMU'
    rows=check.rows(received,False,len(attempts),len(attempts)-received,8,events[0]['laser'])
    if guard.lost_at is not None:rows.insert(0,'定位丢失，请保存后从稳定位置另起一段')
    return dict(session=folder.name,poses=count,replies=received,lost_s=guard.lost_at,rows=rows,
                closed=sum(t['status']=='closed' for t in check.items()))
if __name__=='__main__':
    print(json.dumps(dict(network_calls=0,laser_commands=0,synthetic=[simulate(k) for k in ('door','wall','window')],
               insufficient_baseline=simulate('door',False),synthetic_gap=gap_test(),
               archived=[recorded(Path(d)) for d in sys.argv[1:]]),ensure_ascii=True))
