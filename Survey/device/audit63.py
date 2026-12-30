"""Read-only PVIO/CSV/guide audit for a completed P6.3 session. No board libraries."""
import hashlib
import json
import math
import struct
import sys
from pathlib import Path

S = 1_000_000_000
HEADER = struct.Struct('<4sB3xqI')
IMAGE = struct.Struct('<HHIII')
IMU = struct.Struct('<qI6f')
L1 = struct.Struct('<qiiBBH')
NAMES = ('cam0','imu0','laser0')


def stats(times, seq=None):
    """Intervals in record order. Half-open 1 s bins start at the first sample."""
    n = len(times)
    gaps = sorted(y-x for x,y in zip(times,times[1:]))
    span = (times[-1]-times[0]) if n else 0
    duplicate = n-len(set(times))
    full = max(0, span//S)
    # Never allocate arbitrary storage from an invalid timestamp.
    bins = [0]*full if 0 < full <= 86400 else []
    for t in times:
        k = (t-times[0])//S
        if 0 <= k < len(bins):
            bins[k] += 1
    out = dict(n=n, span_s=round(span/S,6) if n else None,
               hz=round((n-1)*S/span,2) if span>0 else None,
               unique_hz=round((n-duplicate-1)*S/span,2) if span>0 else None,
               nonmonotone=sum(g<=0 for g in gaps), backwards=sum(g<0 for g in gaps),
               duplicate_ts=duplicate, full_seconds=len(bins),
               min_1s=min(bins,default=None), max_1s=max(bins,default=None),
               max_ms=round(gaps[-1]/1e6,3) if gaps else None)
    for p in (50,95,99):
        out[f'p{p}_ms'] = round(gaps[math.ceil(len(gaps)*p/100)-1]/1e6,3) if gaps else None
    for ms in (50,67,100,200,500):
        out[f'over_{ms}ms'] = sum(g>ms*1_000_000 for g in gaps)
    if seq is not None:
        out.update(duplicate_seq=len(seq)-len(set(seq)),
                   missing_seq=sum(max(0,b-a-1) for a,b in zip(seq,seq[1:])),
                   backwards_seq=sum(b<a for a,b in zip(seq,seq[1:])))
    return out,bins


def raw_check(path, attempts, issues):
    """Compare timestamp and acquisition identity, not just counts, in file order."""
    digest = {k:hashlib.sha256() for k in NAMES}
    counts = dict.fromkeys(NAMES,0)
    seen, failed = [], 0
    def add(name,values):
        digest[name].update((','.join(map(str,values))+'\n').encode())
        counts[name] += 1
    try:
        with path.open('rb') as raw:
            while True:
                h=raw.read(HEADER.size)
                if not h:
                    break
                magic,kind,ts,size=HEADER.unpack(h)
                if magic!=b'PVIO' or not 0<size<4_000_000:
                    raise ValueError('packet header')
                data=raw.read(size)
                if len(data)!=size:
                    raise ValueError('truncated packet')
                if kind==1:
                    if IMU.unpack_from(data)[0]!=ts:
                        raise ValueError('imu time')
                    for t,hw,*_ in IMU.iter_unpack(data):
                        add('imu0',(t,hw))
                elif kind==4:
                    values=L1.unpack(data)
                    if values[0]!=ts:
                        raise ValueError('laser time')
                    # L1 binary: timestamp, millimetres, sequence. CSV: timestamp, sequence, millimetres.
                    t,mm,seq,src,flags,quality=values
                    add('laser0',(t,seq,mm,src,flags,quality))
                elif kind==5:
                    w,h,seq,exp,gain=IMAGE.unpack_from(data)
                    add('cam0',(ts,seq,w,h,exp,gain))
                    if ((w,h)!=(640,480) or data[IMAGE.size:IMAGE.size+2]!=b'\xff\xd8'
                            or data[-2:]!=b'\xff\xd9'):
                        failed += 1
                    if (seq,ts) in attempts:
                        seen.append(seq)
                elif kind!=3:
                    raise ValueError('unknown packet type')
    except (ValueError,OSError,struct.error) as e:
        issues.append('PVIO '+str(e))
    return counts,digest,failed,seen


def read_csv(path,name,issues):
    digest=hashlib.sha256()
    times,seq=[],[]
    count=bad=manual=same=0
    previous=None
    cols=2 if name=='imu0' else 6
    try:
        with path.open(encoding='utf-8-sig',errors='replace') as fp:
            for row in fp:
                if not row.strip() or row.startswith('#'):
                    continue
                try:
                    values=tuple(map(int,row.strip().split(',')[:cols]))
                    if len(values)!=cols:
                        raise ValueError()
                except ValueError:
                    bad+=1
                    continue
                count+=1
                digest.update((','.join(map(str,values))+'\n').encode())
                if name=='laser0':
                    if values[4]==2:
                        manual+=1
                        continue
                    pair=(values[0],values[2])
                    same+=int(pair==previous)
                    previous=pair
                times.append(values[0])
                if name!='imu0':
                    seq.append(values[1])
    except OSError:
        issues.append(name+' CSV missing or unreadable')
    if bad:
        issues.append(f'{name} bad rows {bad}')
    out,bins=stats(times,None if name=='imu0' else seq)
    if name=='laser0':
        out.update(manual_shots=manual,duplicate_ts_mm=same,continuous_n=len(times),
                   n=count,rate_basis='continuous_only')
    if name=='cam0':
        out['fps_by_second']=bins
    span=(times[0],times[-1]) if times else None
    return out,digest.digest(),span


def guide_data(d,warnings):
    events=[]
    report={}
    for ext in ('jsonl','json'):
        p=d/('coverage_p63.'+ext)
        try:
            data=p.read_text(encoding='utf-8-sig',errors='replace')
        except OSError:
            warnings.append(p.name+' missing')
            continue
        for line in (data.splitlines() if ext=='jsonl' else [data]):
            if not line.strip():
                continue
            try:
                obj=json.loads(line)
                if not isinstance(obj,dict):
                    raise ValueError()
                if ext=='jsonl':
                    events.append(obj)
                else:
                    report=obj
            except ValueError:
                warnings.append(p.name+' malformed record')
    return events,report


def inspect(d):
    d=Path(d)
    issues,warnings=[],[]
    events,report=guide_data(d,warnings)
    requests=[x for x in events if x.get('event')=='map_attempt']
    pairs=set()
    for e in requests:
        if type(e.get('seq')) is int and type(e.get('ts_ns')) is int:
            pairs.add((e['seq'],e['ts_ns']))
    counts,digests,failed,seen=raw_check(d/'session.pvio',pairs,issues)
    if len(requests)!=len(pairs) or len(seen)!=len(pairs) or report.get('requested',len(requests))!=len(requests):
        warnings.append('MAP attempt list does not match PVIO or report')
    streams,spans={},[]
    for name in NAMES:
        stream,identity,span=read_csv(d/(name+'.csv'),name,issues)
        ok=counts[name]==stream['n'] and identity==digests[name].digest()
        stream.update(pvio_n=counts[name],pvio_csv_match=ok)
        if not ok:
            issues.append(name+' PVIO/CSV mismatch')
        streams[name]=stream
        if span:
            spans.append(span)
    overlap=max(0,min(b for a,b in spans)-max(a for a,b in spans)) if len(spans)==3 else 0
    try:
        with (d/'vio_board_traj.txt').open() as f:
            poses=sum(1 for x in f if x.strip() and not x.startswith('#'))
    except OSError:
        poses=0
        warnings.append('trajectory unavailable')
    cam=streams['cam0']
    rules=dict(full_seconds_ge_10=cam['full_seconds']>=10,
               average_29_5_to_30_5=29.5<=(cam['hz'] or 0)<=30.5,
               all_full_seconds_29_to_31=bool(cam['fps_by_second']) and all(29<=n<=31 for n in cam['fps_by_second']),
               p95_le_40ms=cam['p95_ms'] is not None and cam['p95_ms']<=40,
               no_gap_over_50ms=not cam['over_50ms'],
               timestamps_strict=not cam['nonmonotone'],
               sequence_contiguous=not any(cam[k] for k in ('duplicate_seq','missing_seq','backwards_seq')),
               integrity=not issues and not failed)
    cam['stable_30fps']=all(rules.values())
    return dict(session=d.name,streams=streams,stable_30fps=cam['stable_30fps'],
                stability_checks=rules,three_stream_overlap_s=round(overlap/S,6),
                issues=issues,warnings=warnings,jpeg_header_fail=failed,
                poses=poses,map_verified=seen,
                info={k:v for k,v in report.items() if k!='geometry'},
                events=[e for e in events if e.get('event') not in ('coverage','stop','start')])


if __name__=='__main__':
    print(json.dumps(inspect(Path(sys.argv[1])),ensure_ascii=False,indent=2))
