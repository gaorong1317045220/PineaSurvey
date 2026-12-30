"""P6.0A offline import of an unmodified PineCAM JPEG PVIO session.

Align digital clocks only. Relative seconds use the legacy board VIO origin.
Camera read completion and UART batch read timestamps are NOT acquisition times.
"""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation

if __package__:
    from . import pvio_check as pv, trajectory_clock as tc
else:
    import pvio_check as pv
    import trajectory_clock as tc


def sha(file):
    with file.open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def calibration(path):
    j = json.loads(path.read_text(encoding="utf-8-sig"))
    cal = {name: np.array(j[key], float) for name, key in
           (("K","K"), ("D","dist"), ("Ric","R_ic"), ("laser_p","p0_m"), ("laser_d","u_hat"))}
    cal["pic"] = np.array(j.get("p_ic",[0.,0.,0.]), float)
    for name, shape in zip(("K","D","Ric","pic","laser_p","laser_d"),
                           ((3,3),(4,),(3,3),(3,),(3,),(3,))):
        pv.check(cal[name].shape == shape and np.isfinite(cal[name]).all(), f"invalid {name}")
    R = cal["Ric"]
    pv.check(np.max(np.abs(R.T @ R - np.eye(3))) < 1e-5 and np.linalg.det(R)>0., "bad camera rotation")
    pv.check(abs(np.linalg.norm(cal["laser_d"])-1)<1e-5, "bad laser direction")
    pv.check(cal["K"][0,0]>0 and cal["K"][1,1]>0 and np.allclose(cal["K"][2],[0,0,1]), "bad intrinsics")
    return cal, "p_ic" in j


def seconds(ns, origin):
    return (np.asarray(ns, np.int64) - int(origin)) * 1e-9


def write_json(path, data):
    with path.open("x",encoding="utf8") as f:
        json.dump(data,f,ensure_ascii=False,indent=2,allow_nan=False)


def unpack(src,out):
    frames, imu, laser, buttons = [], [], [], []
    with src.open("rb") as f:
        while h := f.read(pv.HEADER.size):
            magic, kind, ts, size = pv.HEADER.unpack(h)
            pv.check(magic == b"PVIO" and 0 < size <= 32*1024**2,"bad PVIO packet")
            chunk = f.read(size)
            pv.check(len(chunk)==size, "incomplete PVIO payload")
            if kind==5:
                w,h,seq,exp,gain=pv.CAM.unpack_from(chunk)
                pv.check((w,h)==(640,480),"VGA calibration required")
                content=memoryview(chunk)[pv.CAM.size:]
                target=out / "images" / f"{len(frames):06d}.jpg"
                with target.open("xb") as img:
                    img.write(content)
                digest=hashlib.sha256(content).hexdigest()
                pv.check(sha(target)==digest, "invalid copied JPEG")
                frames.append((ts,seq,exp,gain,digest))
            elif kind==1:
                imu.extend(pv.IMU.iter_unpack(chunk))
            elif kind==4:
                row=pv.L1.unpack(chunk)
                (buttons if row[4]==2 else laser).append(row)
            else:
                pv.check(kind==3,"only JPEG recordings are supported")
    return frames,imu,laser,buttons


def write_table(path, names, data):
    with path.open("x", encoding="utf8", newline="") as f:
        w=csv.writer(f)
        w.writerow(names)
        w.writerows(data)


def same_batch(rx_ns):
    """Flag BOTH sides of a timestamp collision. Do not make up per-range times."""
    eq=np.diff(rx_ns)==0
    return np.logical_or(np.r_[False,eq],np.r_[eq,False])


def details(out,buttons):
    """Generate human-readable audit tables from the exact NPZ consumed by BA."""
    with np.load(out/"raw.npz", allow_pickle=False) as file:
        a=dict(file)
    source=json.loads((out/"sources.json").read_text(encoding="utf8"))
    times=[a[k] for k in ("t","ti","tl")]
    for ts,stamp in zip(times,("cam_ns","imu_ns","rx_ns")):
        pv.check(np.array_equal(np.rint(ts*1e9).astype(np.int64)+a["epoch_ns"],a[stamp]),
                 f"clock conversion lost nanoseconds for {stamp}")
    t,ti,tl=times
    ids=a["pose_idx"]
    tp=t[ids]
    first,last=max(x[0] for x in times),min(x[-1] for x in times)
    pv.check(first<last and len(tp)>1,"no overlap")
    def covered(ts,lo,hi):
        return int(np.count_nonzero((ts>=lo)&(ts<=hi)))
    hit=same_batch(a["rx_ns"])
    def imu_rows():
        for i,s in enumerate(ti):
            yield (i,a["imu_ns"][i],f"{s:.9f}",a["hw_ticks"][i],*a["acc"][i],*a["gyro"][i])
    def laser_rows():
        for i,s in enumerate(tl):
            yield (i,a["rx_ns"][i],f"{s:.9f}",a["lseq"][i],round(a["dist"][i]*1000),
                   a["source"][i],a["flags"][i],a["quality"][i],int(hit[i]),int(tp[0]<=s<=tp[-1]))
    def pose_rows():
        for j,i in enumerate(ids):
            yield (j,i,a["seq"][i],a["cam_ns"][i],f"{tp[j]:.9f}",*a["pwi"][j],*a["Rwi"][j].ravel())
    write_table(out/"imu.csv",("idx","mapped_ns","time_s","hw_tick_25us","ax_m_s2","ay_m_s2","az_m_s2",
                              "gx_rad_s","gy_rad_s","gz_rad_s"),imu_rows())
    write_table(out/"laser.csv",("idx","read_ns","time_s","seq","mm","source","flags","quality",
                                "shared_read_timestamp","within_pose_span"),laser_rows())
    write_table(out/"poses.csv",("idx","frame_idx","seq","cam_read_ns","time_s","pwi_x","pwi_y","pwi_z",
                                *(f"Rwi_{i}{j}" for i in range(3) for j in range(3))),pose_rows())
    write_table(out/"button_events.csv",("press_ns","mm_median","reused_seq","src","flag","quality"),buttons)
    seconds_map=dict(zip(("camera","imu","laser"),times))
    summary=dict(
        version="P6.0 A",take=source["take"],source_sha256=source["sha256"]["session.pvio"],
        epoch_monotonic_ns=int(a["epoch_ns"]),clock_roundtrip_ns=0,
        shared_timestamp_span_s=[first,last],pose_timestamp_span_s=[float(tp[0]),float(tp[-1])],
        in_shared_span={k:covered(v,first,last) for k,v in seconds_map.items()},
        in_pose_span={k:covered(v,tp[0],tp[-1]) for k,v in seconds_map.items()},
        pose_count=len(ids),first_frame_with_pose=int(ids[0]),last_frame_with_pose=int(ids[-1]),
        laser_samples_sharing_read_timestamp=int(hit.sum()),laser_quality_nonzero=int((a["quality"]!=0).sum()),
        button_pseudomeasurements_excluded=len(buttons),optical_sync_estimated=False,
        time_definitions=dict(
            t="Clock after cam.read() in seconds, not VSYNC or optical centre.",
            ti="FIFO 25 us ticks mapped by board IIR against host burst end. Keep original mapping.",
            tl="After serial os.read(). Multiple observations can have the same UART batch read timestamp.",
            poses="Legacy TUM clock matched to camera reads only. No VIO position extrapolation or interpolation."),
        calibration=dict(
            K_D="640x480 OpenCV pinhole radtan k1 k2 p1 p2. Original JPEG coordinates.",
            Ric_pic="X_i = Ric @ X_c + pic. p_ic is zero when missing from legacy board_calib.json.",
            pic_is_zero_fallback=not source["board_has_p_ic"],
            pic_prior="Separate 20 mm physical prior from openvins/config/pinecam/kalibr_imucam_chain.yaml, unverified.",
            laser="X_c = laser_p + dist * laser_d in metres. Original beam model, not a depth map.",
            Rwi_pwi="X_w = Rwi @ X_i + pwi, Hamilton scalar-last quaternions in the TUM source, metres."),
        output_sha256={name:sha(out/name) for name in ("frames.csv","raw.npz","clock.json","audit.json",
                       "poses.csv","imu.csv","laser.csv","button_events.csv","sources.json")})
    write_json(out/"timeline.json",summary)


def ingest(take,board,out):
    take,board,out=(Path(p).resolve() for p in (take,board,out))
    pv.check(not out.is_relative_to(take) and not out.is_relative_to(board.parent),"use a separate destination")
    pv.check(not out.exists() or (out.is_dir() and not any(out.iterdir())),"output must be new or empty")
    paths = [take/p for p in ("session.pvio","cam0.csv","imu0.csv","laser0.csv","vio_board_traj.txt")] + [board]
    sources = {p.name:sha(p) for p in paths}
    cal,pic_known=calibration(board)
    audit=pv.audit(take)
    clock=tc.align(take)
    t0=clock["epoch_ns"]
    traj=np.loadtxt(take/"vio_board_traj.txt",ndmin=2)
    pv.check(np.max(np.abs(np.linalg.norm(traj[:,4:8],axis=1)-1)) < 1e-3,"bad VIO quaternions")
    (out/"images").mkdir(parents=True)
    frames,imu,laser,buttons=unpack(take/"session.pvio",out)
    pv.check(imu and laser and frames,"all three streams are required")
    cam_ns,seq,exp,gain=np.array([v[:4] for v in frames],dtype=np.int64).T
    imu_ns,ticks=np.array([v[:2] for v in imu],dtype=np.int64).T
    sensors=np.array([v[2:] for v in imu],dtype=np.float64)
    rx_ns,mm,lseq,src,flags,quality=np.asarray(laser,dtype=np.int64).T
    pv.check((np.diff(imu_ns)>0).all() and (np.diff(rx_ns)>=0).all(),"non-monotone sensor clock")
    pose_idx=np.searchsorted(cam_ns,clock["camera_read_ns"])
    pv.check(np.array_equal(seq[pose_idx],clock["camera_seq"]),"trajectory match failure")
    pv.check(audit["sha256"]==sources["session.pvio"] and all(sha(p)==sources[p.name] for p in paths),
             "input changed while importing")
    arrays=dict(epoch_ns=t0, t=seconds(cam_ns,t0),seq=seq,exp_us=exp,gain=gain,cam_ns=cam_ns,
                ti=seconds(imu_ns,t0),imu_ns=imu_ns,hw_ticks=ticks,acc=sensors[:,:3],gyro=sensors[:,3:],
                tl=seconds(rx_ns,t0),rx_ns=rx_ns,dist=mm*.001,lseq=lseq,flags=flags,source=src,quality=quality,
                pose_idx=pose_idx,pwi=traj[:,1:4],Rwi=Rotation.from_quat(traj[:,4:8]).as_matrix(),
                pic_prior=np.array([.000555,.000381,-.019989]), **cal)
    write_json(out/"audit.json",audit)
    write_json(out/"clock.json",clock)
    write_json(out/"sources.json",dict(take=take.name,sha256=sources,board_has_p_ic=pic_known))
    with (out/"frames.csv").open("x",encoding="utf8",newline="") as fp:
        w=csv.writer(fp)
        w.writerow(("frame_idx","cam_read_ns","seq","exposure_us","gain","jpeg_sha256","time_s"))
        for i,row in enumerate(frames):
            w.writerow([i,*row,f"{arrays['t'][i]:.9f}"])
    with (out/"raw.npz").open("xb") as fp:
        np.savez(fp,**arrays)
    details(out,buttons)
    print(take.name, "frames/IMU/L1/poses", len(frames),len(imu),len(laser),len(pose_idx), "origin",t0)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("take",type=Path)
    parser.add_argument("board",type=Path)
    parser.add_argument("out",type=Path)
    args=parser.parse_args()
    ingest(args.take,args.board,args.out)
