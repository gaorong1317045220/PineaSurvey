#!/usr/bin/env python3
"""
Audit a recorded PineCam session (IMU drops/excitation, camera FPS/drops, chessboard detection rate)
and compute OpenCV camera intrinsics (both pinhole-radtan and pinhole-equi) + Kalibr camchain.yaml.
"""

import argparse
import json
import math
import os
import struct

import cv2
import numpy as np

PKT_HEADER = struct.Struct("<4sB3xqI")
IMG_HEADER = struct.Struct("<HHIII")
PKT_IMG, PKT_IMG_JPEG = 2, 5


def main() -> int:
    ap = argparse.ArgumentParser(description="Audit PineCam calibration recording & solve OpenCV camera intrinsics")
    ap.add_argument("rec_dir", help="Recording folder containing session.pvio and imu0.csv")
    ap.add_argument("--cols", type=int, default=11)
    ap.add_argument("--rows", type=int, default=8)
    ap.add_argument("--square-mm", type=float, default=30.0)
    ap.add_argument("--step", type=int, default=15, help="Sample 1 of every N frames (~2Hz for step=15)")
    ap.add_argument("--out-dir", default="")
    args = ap.parse_args()

    out_dir = args.out_dir or os.path.join(args.rec_dir, "audit_out")
    os.makedirs(out_dir, exist_ok=True)

    # 1. IMU audit
    imu = np.loadtxt(os.path.join(args.rec_dir, "imu0.csv"), delimiter=",", comments="#")
    dts_imu = np.diff(imu[:, 0]) * 1e-6
    gyro = imu[:, 2:5]
    acc = imu[:, 5:8]
    print(f"=== IMU AUDIT (n={len(imu)}, dur={(imu[-1,0]-imu[0,0])*1e-9:.2f}s) ===")
    print(f"  dt_ms: mean={dts_imu.mean():.3f} std={dts_imu.std():.3f} max={dts_imu.max():.3f} drops(>7.2ms)={(dts_imu>7.2).sum()}")
    print(f"  gyro_deg_s min={np.degrees(gyro.min(axis=0)).round(1)} max={np.degrees(gyro.max(axis=0)).round(1)} std={np.degrees(gyro.std(axis=0)).round(1)}")
    print(f"  acc_m_s2   min={acc.min(axis=0).round(2)} max={acc.max(axis=0).round(2)} std={acc.std(axis=0).round(2)}")

    # 2. Camera audit & chessboard detection
    pvio_path = os.path.join(args.rec_dir, "session.pvio")
    sq_m = args.square_mm / 1000.0
    objp = np.zeros((args.rows * args.cols, 3), np.float32)
    objp[:, :2] = np.mgrid[0 : args.cols, 0 : args.rows].T.reshape(-1, 2) * sq_m
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 1e-4)

    objpoints, imgpoints = [], []
    cam_ts = []
    checked = 0
    detected = 0
    img_idx = 0
    img_size = None

    with open(pvio_path, "rb") as fp:
        while True:
            hdr = fp.read(PKT_HEADER.size)
            if len(hdr) < PKT_HEADER.size:
                break
            magic, ptype, ts_ns, plen = PKT_HEADER.unpack(hdr)
            payload = fp.read(plen)
            if len(payload) < plen:
                break
            if ptype in (PKT_IMG, PKT_IMG_JPEG):
                cam_ts.append(ts_ns)
                if img_idx % args.step == 0:
                    checked += 1
                    w, h, seq, exp_us, gain = IMG_HEADER.unpack_from(payload, 0)
                    if ptype == PKT_IMG:
                        frame = np.frombuffer(payload, dtype=np.uint8, offset=IMG_HEADER.size).reshape((h, w))
                    else:
                        frame = cv2.imdecode(
                            np.frombuffer(payload, dtype=np.uint8, offset=IMG_HEADER.size),
                            cv2.IMREAD_GRAYSCALE,
                        )
                    img_size = (frame.shape[1], frame.shape[0])
                    ok, corners = cv2.findChessboardCorners(
                        frame,
                        (args.cols, args.rows),
                        cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_FAST_CHECK,
                    )
                    if ok:
                        c2 = cv2.cornerSubPix(frame, corners, (11, 11), (-1, -1), criteria)
                        objpoints.append(objp)
                        imgpoints.append(c2)
                        detected += 1
                img_idx += 1

    dts_cam = np.diff(cam_ts) * 1e-6
    print(f"\n=== CAMERA AUDIT (n={len(cam_ts)}, dur={(cam_ts[-1]-cam_ts[0])*1e-9:.2f}s) ===")
    print(f"  dt_ms: mean={dts_cam.mean():.2f} std={dts_cam.std():.2f} p95={np.percentile(dts_cam,95):.2f} max={dts_cam.max():.2f} drops(>50ms)={(dts_cam>50).sum()}")
    print(f"  Chessboard {args.cols}x{args.rows} detected: {detected}/{checked} sampled frames ({100.0*detected/max(checked,1):.1f}%)")

    if detected < 10:
        print("  [WARN] Too few chessboard detections for reliable camera calibration!")
        return 1

    all_pts = np.vstack([c.reshape(-1, 2) for c in imgpoints])
    print(f"  Corner coverage: X=[{all_pts[:,0].min():.0f}..{all_pts[:,0].max():.0f}]/{img_size[0]}  Y=[{all_pts[:,1].min():.0f}..{all_pts[:,1].max():.0f}]/{img_size[1]}")

    # 1) Pinhole-Radtan (k1, k2, p1, p2)
    rms_rt, K_rt, dist_rt, _, _ = cv2.calibrateCamera(objpoints, imgpoints, img_size, None, None, flags=cv2.CALIB_FIX_K3)
    fx, fy, cx, cy = K_rt[0, 0], K_rt[1, 1], K_rt[0, 2], K_rt[1, 2]
    hfov = math.degrees(2 * math.atan(img_size[0] / (2 * fx)))
    vfov = math.degrees(2 * math.atan(img_size[1] / (2 * fy)))
    d4 = dist_rt.ravel()[:4]
    print(f"\n=== PINHOLE-RADTAN (Kalibr: pinhole-radtan) ===")
    print(f"  RMS reprojection error: {rms_rt:.4f} px")
    print(f"  fx={fx:.2f}, fy={fy:.2f}, cx={cx:.2f}, cy={cy:.2f}  (FoV: {hfov:.1f} x {vfov:.1f} deg)")
    print(f"  dist [k1,k2,p1,p2] = {[round(float(x), 6) for x in d4]}")

    # 2) Fisheye / Equidistant comparison
    best_model = "radtan"
    best_rms = rms_rt
    best_K = K_rt
    best_dist = d4
    try:
        obj_fe = [o.reshape(-1, 1, 3).astype(np.float64) for o in objpoints]
        img_fe = [c.astype(np.float64) for c in imgpoints]
        K_fe = np.eye(3, dtype=np.float64)
        D_fe = np.zeros((4, 1), dtype=np.float64)
        fe_flags = cv2.fisheye.CALIB_RECOMPUTE_EXTRINSIC | cv2.fisheye.CALIB_FIX_SKEW
        rms_fe, K_fe, D_fe, _, _ = cv2.fisheye.calibrate(obj_fe, img_fe, img_size, K_fe, D_fe, flags=fe_flags)
        print(f"\n=== PINHOLE-EQUIDISTANT (Kalibr: pinhole-equi) ===")
        print(f"  RMS reprojection error: {rms_fe:.4f} px")
        print(f"  fx={K_fe[0,0]:.2f}, fy={K_fe[1,1]:.2f}, cx={K_fe[0,2]:.2f}, cy={K_fe[1,2]:.2f}")
        print(f"  dist [k1,k2,k3,k4] = {[round(float(x), 6) for x in D_fe.ravel()]}")
        if rms_fe + 0.05 < rms_rt:
            best_model = "equidistant"
            best_rms = rms_fe
            best_K = K_fe
            best_dist = D_fe.ravel()
    except Exception as e:
        print(f"  Fisheye fit skipped: {e}")

    with open(os.path.join(out_dir, "cam_intrinsics_opencv.json"), "w", encoding="utf-8") as f:
        json.dump(
            {
                "width": img_size[0],
                "height": img_size[1],
                "model": f"pinhole-{best_model}",
                "rms_px": float(best_rms),
                "K": best_K.tolist(),
                "dist": [float(x) for x in best_dist],
                "detected_frames": detected,
                "checked_frames": checked,
            },
            f,
            indent=2,
        )

    kalibr_dist_model = "equidistant" if best_model == "equidistant" else "radtan"
    bfx, bfy, bcx, bcy = best_K[0, 0], best_K[1, 1], best_K[0, 2], best_K[1, 2]
    cam_yaml = f"""cam0:
  cam_overlaps: []
  camera_model: pinhole
  distortion_coeffs: [{best_dist[0]:.8f}, {best_dist[1]:.8f}, {best_dist[2]:.8f}, {best_dist[3]:.8f}]
  distortion_model: {kalibr_dist_model}
  intrinsics: [{bfx:.6f}, {bfy:.6f}, {bcx:.6f}, {bcy:.6f}]
  resolution: [{img_size[0]}, {img_size[1]}]
  rostopic: /cam0/image_raw
"""
    with open(os.path.join(out_dir, "camchain_opencv.yaml"), "w", encoding="utf-8") as f:
        f.write(cam_yaml)
    print(f"\n[OK] Best model: pinhole-{kalibr_dist_model} (RMS={best_rms:.4f}px) -> saved camchain_opencv.yaml")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
