"""Recover missing historical samples for PC reconstruction, never publish them live.

python3 -B backfill66.py session_dir --calib /root/vio_capture/board_calib.json --out extra.csv
Only a fully checked P6.9 same-exposure overlap is eligible. Raw timestamps are matched
back to actual exposures; no camera poses are interpolated across a gap.
"""
import argparse,bisect,csv,json,math
from pathlib import Path
from guard64 import apply,Health
from vio63 import quat_xyzw_to_rotmat as rot

def exact(times,ts):
    i=bisect.bisect_right(times,ts-5000)
    candidates=times[i:bisect.bisect_left(times,ts+5000)]
    if len(candidates)!=1:raise ValueError('ambiguous or missing exposure')
    return candidates[0]

def gate(a,b):
    return math.dist(a[1],b[1])<.003 and max(abs(x-y) for r,s in zip(a[0],b[0]) for x,y in zip(r,s))<.003

def candidate(d,origin,frames,live,entries,calib):
    lost,align,ready=entries
    start=max((t for t in live if live[t]['epoch']<ready['epoch']),default=None)
    if start is None or live[start]['state'] not in ('RELOC','TRACK'):return []
    stop=min((t for t in live if live[t]['epoch']==ready['epoch'] and live[t]['state']=='RELOC'),default=None)
    if not stop or stop<=start or abs((stop-origin)/1.e9-ready['pose_s'])>.00002:return []
    T=align['T']
    R,p=calib['R_ic'],calib.get('p_ic') or calib.get('t_ic') or [.000555,.000381,-.019989]
    path=d/('raw64_%03d.txt'%ready['gen'])
    loc={}
    health=Health()
    for line in path.read_text('utf8').splitlines():
        if not line.strip() or line.startswith('#'):continue
        a=list(map(float,line.split()))
        if len(a)!=8:raise ValueError('pose columns')
        t=exact(frames,origin+round((a[0]-1700000000.)*1e9))
        if t>stop:break
        if health.update((t-origin)*1e-9,a[1:4],a[4:]):return []
        if any(not math.isfinite(v) for v in a):return []
        norm=math.sqrt(sum(v*v for v in a[4:]))
        local=apply((rot(*(v/norm for v in a[4:])),a[1:4]),R,p)
        loc[t]=apply(T,*local)
    matches=[t for t in loc if t<=start and t in live and live[t]['epoch']==live[start]['epoch']]
    if len(matches)<5 or start-matches[-1]>150000000 or stop not in loc:return []
    for t in matches[-5:]+[stop]:
        if not gate(loc[t],live[t]['pose']):return []
    return [(t,(t-origin)*1.e-9,ready['epoch'],'BACKFILL',*pos,*sum(map(tuple,r),()))
            for t,(r,pos) in loc.items() if start<t<stop and t not in live]

def extract(folder,calibration):
    d=Path(folder)
    events=[json.loads(s) for s in (d/'vio64.jsonl').read_text('utf8').splitlines() if s]
    if not events or events[-1]['event']!='end' or events[0].get('profile')!='P6.9':
        raise ValueError('not a completed P6.9 session')
    origin=next(e['origin_ns'] for e in events if e['event']=='timebase')
    frames=[int(s.split(',')[0]) for s in (d/'cam0.csv').read_text('utf8').splitlines()
            if s.strip() and not s.startswith('#')]
    if any(b<=a for a,b in zip(frames,frames[1:])):raise ValueError('camera timestamps')
    live={}
    with (d/'poses64.csv').open(encoding='utf8') as f:
        for row in csv.DictReader(f):
            r=[[float(row['r%d%d'%(i,j)]) for j in range(3)] for i in range(3)]
            t=int(row['ts_ns'])
            live[t]=dict(state=row['state'],epoch=int(row['epoch']),pose=(r,[float(row[k]) for k in 'xyz']))
    lost=alignment=check=None
    rows=[]
    for e in events:
        kind=e['event']
        if kind=='lost':
            lost=e if e['reason'] in ('pipe','exit','timeout') else None
            alignment=check=None
        elif kind in ('still_reanchor','pause_stationary','worker_error'):
            lost=alignment=check=None
        elif kind=='overlap_check' and e['frames']>=5 and e['max_delta_mm']<=30 and e['max_delta_deg']<=1.5:
            check=e
        elif kind=='alignment':
            alignment=e if e.get('source')=='overlap' else None
        elif kind=='ready':
            if (lost and alignment and check and e['state']=='RELOC' and
                e['gen']==alignment['gen']==check['gen']==lost['gen']+1 and
                e['epoch']==alignment['epoch']==check['epoch']==lost['epoch']):
                rows.extend(candidate(d,origin,frames,live,(lost,alignment,e),calibration))
            lost=alignment=check=None
    if any(a[0]>=b[0] for a,b in zip(rows,rows[1:])):raise ValueError('duplicate recovered time')
    return rows

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('session',type=Path)
    ap.add_argument('--calib',type=Path,default=Path('/root/vio_capture/board_calib.json'))
    ap.add_argument('--out',type=Path,required=True)
    args=ap.parse_args()
    rows=extract(args.session,json.loads(args.calib.read_text('utf8')))
    with args.out.open('x',encoding='utf8',newline='') as f:
        writer=csv.writer(f)
        writer.writerow('ts_ns,t_s,epoch,state,x,y,z,r00,r01,r02,r10,r11,r12,r20,r21,r22'.split(','))
        writer.writerows(rows)
    print(json.dumps({'extra':len(rows),'first':rows[0][1] if rows else None,'last':rows[-1][1] if rows else None}))
if __name__=='__main__':main()
