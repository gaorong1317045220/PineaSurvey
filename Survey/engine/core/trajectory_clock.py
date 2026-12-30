"""Resolve the legacy board VIO synthetic TUM epoch from actual saved camera timestamps.

No time interpolation, measurements, camera latency estimation or pose modifications.
Require a unique one-to-one match for all poses. New firmware should log the origin directly.
"""
import argparse
import csv
import json
from pathlib import Path

import numpy as np


def records(path):
    with path.open(encoding='utf-8-sig', newline='') as f:
        for row in csv.reader(f):
            if row and not row[0].startswith('#'):
                yield row


def match(cam, elapsed, origins):
    if (len(elapsed)<10 or len(cam)<10 or np.any(np.diff(cam)<=0)
            or np.any(np.diff(elapsed)<=0) or not np.isfinite(elapsed).all()):
        raise ValueError('need at least ten strictly increasing camera and trajectory stamps')
    stats = {}
    accepted = {}
    for label,t0 in origins.items():
        wanted = np.rint(elapsed*1e9).astype(np.int64) + t0
        hi = np.searchsorted(cam,wanted).clip(1,len(cam)-1)
        idx = hi - (np.abs(cam[hi-1]-wanted) < np.abs(cam[hi]-wanted))
        error = np.abs(cam[idx]-wanted)
        # The legacy writer rounds seconds to six decimal places.
        ok = int((error <= 2000).sum())
        stats[label] = dict(t0_ns=int(t0), matched_within_2us=ok,
                            median_abs_us=float(np.median(error))/1e3,
                            max_abs_us=float(error.max())/1e3)
        if ok == len(elapsed) and (np.diff(idx)>0).all():
            accepted[int(t0)] = idx
    if len(accepted) != 1:
        raise ValueError(f'unresolved epoch, no unique full match: {stats}')
    t0, idx = next(iter(accepted.items()))
    return t0,idx,stats


def align(folder):
    cam_meta = list(records(folder/'cam0.csv'))
    cam = np.array([int(r[0]) for r in cam_meta], np.int64)
    origins = dict(camera=int(cam[0]))
    for k in ('imu','laser'):
        row = next(records(folder/(k+'0.csv')),None)
        if row:
            origins[k] = int(row[0])
    traj = np.loadtxt(folder/'vio_board_traj.txt', ndmin=2)
    if traj.shape[1]!=8 or not np.isfinite(traj).all():
        raise ValueError('invalid pose rows')
    # The VIO consumer may have started part way through an IMU burst.
    # Prefer its logged clock. Never fit a free offset or relax the 2 us gate.
    log = folder/'vio64.jsonl'
    if log.is_file():
        events = [json.loads(line) for line in log.read_text(encoding='utf-8-sig').splitlines() if line.strip()]
        epochs = [int(v['origin_ns']) for v in events if v.get('event') == 'timebase']
        if len(epochs) != 1:
            raise ValueError('missing or ambiguous VIO timebase')
        candidates = {'logged':epochs[0]}
    else:
        candidates = origins.copy()
        for i,row in enumerate(records(folder/'imu0.csv')):
            if i >= 16: break
            if i: candidates[f'imu_{i}'] = int(row[0])
    t0,idx,stats = match(cam,traj[:,0]-1700000000.,candidates)
    return dict(take=folder.name, epoch_ns=t0, pose_count=len(idx), candidates=stats,
                camera_seq=[int(cam_meta[i][1]) for i in idx],
                camera_read_ns=cam[idx].tolist(), exposure_time_validated=False,
                corrected_minus_camera_origin_ms=(origins['camera']-t0)/1e6,
                corrected_minus_min_cam_imu_origin_ms=(min(origins['camera'],origins['imu'])-t0)/1e6)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('takes',type=Path,nargs='+')
    parser.add_argument('--report',required=True,type=Path)
    args = parser.parse_args()
    output = [align(p) for p in args.takes]
    for x in output:
        print(x['take'],x['pose_count'],x['epoch_ns'],x['candidates'])
    with args.report.open("x",encoding="utf-8") as f:
        json.dump(output,f,indent=2,ensure_ascii=False)
