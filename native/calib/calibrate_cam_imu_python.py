#!/usr/bin/env python3
"""
Pure-Python Camera-IMU Extrinsic (R_cam_imu, t_cam_imu) & Time-Offset (td) Calibrator.
Uses PnP trajectories from a recorded PineCam .pvio session + 208Hz IMU CSV:
  Stage 1: Rotation-invariant norm cross-correlation -> initial time offset td
  Stage 2: Kabsch SVD on angular velocities -> global initial R_cam_imu (T_CI rotation)
  Stage 3: Nonlinear Huber optimization of (R_CI, td, b_g) matching camera delta-rotations to integrated gyro
  Stage 4: Smoothing spline on camera positions + angular accel -> Huber optimization of (t_CI, g_W, b_a)
Outputs:
  - camchain_imucam_python.yaml (Kalibr / OpenVINS compatible, T_cam_imu = T_CI, t_imu = t_cam + td)
  - cam_imu_alignment_check.png (3-axis gyro & accel overlay verification plot)
"""

import argparse
import json
import math
import os
import struct
import sys

import cv2
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.interpolate import CubicSpline
from scipy.optimize import least_squares
from scipy.signal import savgol_filter

PKT_HEADER = struct.Struct("<4sB3xqI")
IMG_HEADER = struct.Struct("<HHIII")
PKT_IMG, PKT_IMG_JPEG = 2, 5


def rodrigues_to_rot(v: np.ndarray) -> np.ndarray:
    R, _ = cv2.Rodrigues(np.asarray(v, dtype=np.float64).reshape(3, 1))
    return R


def rot_to_rodrigues(R: np.ndarray) -> np.ndarray:
    v, _ = cv2.Rodrigues(np.asarray(R, dtype=np.float64))
    return v.ravel()


def skew(v: np.ndarray) -> np.ndarray:
    return np.array([
        [0.0, -v[2], v[1]],
        [v[2], 0.0, -v[0]],
        [-v[1], v[0], 0.0],
    ], dtype=np.float64)


def extract_pnp_trajectory(pvio_path: str, K: np.ndarray, dist: np.ndarray, cols: int, rows: int, sq_m: float, step: int = 1):
    objp = np.zeros((rows * cols, 3), np.float64)
    objp[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * sq_m
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 1e-4)

    ts_list = []
    R_wc_list = []
    p_wc_list = []
    reproj_list = []

    idx = 0
    total_imgs = 0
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
                total_imgs += 1
                if idx % step == 0:
                    w, h, seq, exp_us, gain = IMG_HEADER.unpack_from(payload, 0)
                    if ptype == PKT_IMG:
                        frame = np.frombuffer(payload, dtype=np.uint8, offset=IMG_HEADER.size).reshape((h, w))
                    else:
                        frame = cv2.imdecode(
                            np.frombuffer(payload, dtype=np.uint8, offset=IMG_HEADER.size),
                            cv2.IMREAD_GRAYSCALE,
                        )
                    ok, corners = cv2.findChessboardCorners(
                        frame, (cols, rows),
                        cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_FAST_CHECK,
                    )
                    if ok:
                        c2 = cv2.cornerSubPix(frame, corners, (11, 11), (-1, -1), criteria)
                        ok_pnp, rvec, tvec = cv2.solvePnP(objp, c2.astype(np.float64), K, dist, flags=cv2.SOLVEPNP_ITERATIVE)
                        if ok_pnp:
                            proj, _ = cv2.projectPoints(objp, rvec, tvec, K, dist)
                            err = float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - c2.reshape(-1, 2)) ** 2, axis=1))))
                            if err < 1.5:  # reject blurred/outlier frames
                                R_cw, _ = cv2.Rodrigues(rvec)
                                R_wc = R_cw.T
                                p_wc = (-R_cw.T @ tvec).ravel()
                                ts_list.append(ts_ns * 1e-9)
                                R_wc_list.append(R_wc)
                                p_wc_list.append(p_wc)
                                reproj_list.append(err)
                idx += 1

    print(f"[pnp] Extracted {len(ts_list)}/{total_imgs} clean PnP poses (step={step}, median reproj={np.median(reproj_list):.3f} px)")
    return np.array(ts_list, dtype=np.float64), np.array(R_wc_list, dtype=np.float64), np.array(p_wc_list, dtype=np.float64)


def average_imu_intervals(imu_t: np.ndarray, imu_val: np.ndarray, t0_arr: np.ndarray, t1_arr: np.ndarray) -> np.ndarray:
    """Fast exact trapezoidal average of IMU signal over each [t0, t1] interval via cumulative integral."""
    dt = np.diff(imu_t)
    # Cumulative trapezoidal integral at imu_t nodes
    cum = np.zeros_like(imu_val)
    cum[1:] = np.cumsum(0.5 * (imu_val[:-1] + imu_val[1:]) * dt[:, None], axis=0)
    # Linear interpolation of cumulative integral at arbitrary t0, t1
    out = np.empty((len(t0_arr), 3), dtype=np.float64)
    span = np.maximum(t1_arr - t0_arr, 1e-9)
    for ch in range(3):
        c0 = np.interp(t0_arr, imu_t, cum[:, ch])
        c1 = np.interp(t1_arr, imu_t, cum[:, ch])
        out[:, ch] = (c1 - c0) / span
    return out


def kabsch_rotation(A: np.ndarray, B: np.ndarray) -> np.ndarray:
    """Find R in SO(3) minimizing sum || A_i - R @ B_i ||^2."""
    H = B.T @ A
    U, _, Vt = np.linalg.svd(H)
    R = Vt.T @ U.T
    if np.linalg.det(R) < 0:
        Vt[-1, :] *= -1
        R = Vt.T @ U.T
    return R


def main() -> int:
    ap = argparse.ArgumentParser(description="Pure-Python Camera-IMU Calibrator")
    ap.add_argument("rec_dir", help="Recording folder with session.pvio and imu0.csv")
    ap.add_argument("--intrinsics", required=True, help="cam_intrinsics_opencv.json")
    ap.add_argument("--cols", type=int, default=11)
    ap.add_argument("--rows", type=int, default=8)
    ap.add_argument("--square-mm", type=float, default=30.0)
    ap.add_argument("--step", type=int, default=1, help="Process every Nth camera frame (1 = full 30fps)")
    ap.add_argument("--t-start", type=float, default=0.0, help="Start time offset (s) from beginning of recording")
    ap.add_argument("--t-end", type=float, default=0.0, help="End time offset (s) (0 = full recording)")
    ap.add_argument("--out-dir", default="")
    args = ap.parse_args()

    out_dir = args.out_dir or os.path.join(args.rec_dir, "calib_out")
    os.makedirs(out_dir, exist_ok=True)

    with open(args.intrinsics, "r", encoding="utf-8") as f:
        cam_info = json.load(f)
    K = np.array(cam_info["K"], dtype=np.float64)
    dist = np.array(cam_info["dist"], dtype=np.float64)

    # Load IMU
    imu = np.loadtxt(os.path.join(args.rec_dir, "imu0.csv"), delimiter=",", comments="#")
    t_imu_raw = imu[:, 0] * 1e-9
    t_origin = t_imu_raw[0]
    t_imu = t_imu_raw - t_origin
    gyro = imu[:, 2:5]
    acc = imu[:, 5:8]

    # Extract camera PnP trajectory
    pvio_path = os.path.join(args.rec_dir, "session.pvio")
    t_cam_raw, R_wc, p_wc = extract_pnp_trajectory(pvio_path, K, dist, args.cols, args.rows, args.square_mm / 1000.0, step=args.step)
    t_cam = t_cam_raw - t_origin

    if args.t_start > 0.0 or args.t_end > 0.0:
        t_hi = args.t_end if args.t_end > 0.0 else 1e9
        m_cam = (t_cam >= args.t_start) & (t_cam <= t_hi)
        t_cam, R_wc, p_wc = t_cam[m_cam], R_wc[m_cam], p_wc[m_cam]
        print(f"[clip] Clipped camera trajectory to [{args.t_start:.1f}s, {t_hi:.1f}s] -> {len(t_cam)} frames")

    # Build valid consecutive pairs (dt < 0.08s) for angular velocity matching
    dts = np.diff(t_cam)
    valid_pairs = np.where((dts > 0.005) & (dts < 0.08))[0]
    t0 = t_cam[valid_pairs]
    t1 = t_cam[valid_pairs + 1]
    t_mid = 0.5 * (t0 + t1)
    # Keep pairs safely inside IMU range (+/- 0.25s margin for td search)
    in_bounds = (t0 > t_imu[0] + 0.25) & (t1 < t_imu[-1] - 0.25)
    valid_pairs = valid_pairs[in_bounds]
    t0 = t0[in_bounds]
    t1 = t1[in_bounds]
    t_mid = t_mid[in_bounds]

    omega_c = np.empty((len(valid_pairs), 3), dtype=np.float64)
    for k, i in enumerate(valid_pairs):
        dR = R_wc[i].T @ R_wc[i + 1]
        omega_c[k] = rot_to_rodrigues(dR) / (t_cam[i + 1] - t_cam[i])

    # Stage 1: Coarse rotation-invariant time offset search via ||omega|| correlation
    w_c_norm = np.linalg.norm(omega_c, axis=1)
    best_td = 0.0
    best_corr = -1e9
    for td_cand in np.linspace(-0.20, 0.20, 201):
        w_i_avg = average_imu_intervals(t_imu, gyro, t0 + td_cand, t1 + td_cand)
        w_i_norm = np.linalg.norm(w_i_avg, axis=1)
        c = float(np.corrcoef(w_c_norm, w_i_norm)[0, 1])
        if c > best_corr:
            best_corr = c
            best_td = float(td_cand)
    print(f"[stage1] Coarse norm cross-correlation: td={best_td*1000:+.2f} ms (corr={best_corr:.5f})")

    # Stage 2: Global initial R_CI via Kabsch SVD
    w_i_init = average_imu_intervals(t_imu, gyro, t0 + best_td, t1 + best_td)
    # Estimate rough gyro bias from low-motion frames
    bg_init = np.median(w_i_init[w_c_norm < 0.05], axis=0) if np.sum(w_c_norm < 0.05) > 20 else np.zeros(3)
    R_ci_init = kabsch_rotation(omega_c, w_i_init - bg_init[None, :])
    print(f"[stage2] Initial Kabsch R_cam_imu:\n{np.round(R_ci_init, 4)}")

    # Stage 3: Joint Huber nonlinear least-squares for (r_ci, td, b_g)
    # Convention: t_imu = t_cam + td, omega_c(t) = R_CI @ (omega_i(t + td) - b_g)
    def gyro_residuals(params):
        R_ci = rodrigues_to_rot(params[0:3])
        td = params[3]
        bg = params[4:7]
        w_i = average_imu_intervals(t_imu, gyro, t0 + td, t1 + td)
        pred = (w_i - bg[None, :]) @ R_ci.T
        return (omega_c - pred).ravel()

    x0_g = np.concatenate([rot_to_rodrigues(R_ci_init), [best_td], bg_init])
    res_g = least_squares(gyro_residuals, x0_g, loss="huber", f_scale=0.05, max_nfev=200)
    R_ci = rodrigues_to_rot(res_g.x[0:3])
    td = float(res_g.x[3])
    bg = res_g.x[4:7]

    w_i_aligned = (average_imu_intervals(t_imu, gyro, t0 + td, t1 + td) - bg[None, :]) @ R_ci.T
    g_err_deg = np.degrees(omega_c - w_i_aligned)
    g_rms_deg = float(np.sqrt(np.mean(g_err_deg ** 2)))
    print(f"\n=== STAGE 3: ROTATION + TIME OFFSET (Kalibr convention: t_imu = t_cam + td) ===")
    print(f"  timeshift_cam_imu (td): {td*1000:+.3f} ms")
    print(f"  gyro bias [rad/s]     : {[round(float(x), 5) for x in bg]}  ({[round(float(math.degrees(x)), 3) for x in bg]} deg/s)")
    print(f"  gyro alignment RMS    : {g_rms_deg:.3f} deg/s (per-axis std: {np.std(g_err_deg, axis=0).round(3)} deg/s)")
    print(f"  R_cam_imu (R_CI):\n{np.round(R_ci, 6)}")

    # Stage 4: Smooth camera position p_wc(t) -> ddot(p_wc) and angular accel alpha_c(t) -> solve (t_CI, g_W, b_a)
    # Resample continuous camera trajectory on uniform 30Hz grid inside valid span for clean Savitzky-Golay derivatives
    t_grid_start = max(t_cam[0] + 0.3, t_imu[0] - td + 0.3)
    t_grid_end = min(t_cam[-1] - 0.3, t_imu[-1] - td - 0.3)
    dt_u = 1.0 / 30.0
    t_u = np.arange(t_grid_start, t_grid_end, dt_u)

    # Interpolate p_wc and R_wc onto t_u
    cs_p = CubicSpline(t_cam, p_wc, axis=0)
    p_u = cs_p(t_u)

    # Smooth position (window ~0.37s = 11 samples, polyorder 3) -> 2nd derivative = linear acceleration a_wc in W
    win = 11
    a_wc_u = np.column_stack([
        savgol_filter(p_u[:, ch], window_length=win, polyorder=3, deriv=2, delta=dt_u)
        for ch in range(3)
    ])

    # Interpolate R_wc at t_u by nearest-neighbor SLERP from t_cam
    idx_hi = np.clip(np.searchsorted(t_cam, t_u), 1, len(t_cam) - 1)
    idx_lo = idx_hi - 1
    R_wc_u = np.empty((len(t_u), 3, 3), dtype=np.float64)
    for k in range(len(t_u)):
        i0, i1 = idx_lo[k], idx_hi[k]
        alpha = (t_u[k] - t_cam[i0]) / max(t_cam[i1] - t_cam[i0], 1e-9)
        dR = R_wc[i0].T @ R_wc[i1]
        R_wc_u[k] = R_wc[i0] @ rodrigues_to_rot(rot_to_rodrigues(dR) * alpha)

    # Smooth omega_c & angular acceleration alpha_c at t_u from aligned gyro (much cleaner than 2nd diff of PnP!)
    w_c_u_raw = np.column_stack([
        np.interp(t_u + td, t_imu, gyro[:, ch]) - bg[ch] for ch in range(3)
    ]) @ R_ci.T
    w_c_u = np.column_stack([savgol_filter(w_c_u_raw[:, ch], window_length=9, polyorder=3) for ch in range(3)])
    alpha_c_u = np.column_stack([savgol_filter(w_c_u_raw[:, ch], window_length=9, polyorder=3, deriv=1, delta=dt_u) for ch in range(3)])

    # Smooth accelerometer at t_u + td (matching same filter bandwidth!)
    acc_u_raw = np.column_stack([np.interp(t_u + td, t_imu, acc[:, ch]) for ch in range(3)])
    acc_u = np.column_stack([savgol_filter(acc_u_raw[:, ch], window_length=win, polyorder=3) for ch in range(3)])

    # Trim edges affected by SavGol window
    sl = slice(win, -win)
    t_u = t_u[sl]
    R_wc_u = R_wc_u[sl]
    a_wc_u = a_wc_u[sl]
    w_c_u = w_c_u[sl]
    alpha_c_u = alpha_c_u[sl]
    acc_u = acc_u[sl]

    # Equation:
    # R_CI @ (acc_u - b_a) = R_wc_u^T @ (a_wc_u - g_W) + ([alpha_c]x + [w_c]x^2) @ p_CI
    # Precompute K_rot[k] = [alpha_c[k]]x + [w_c[k]]x @ [w_c[k]]x
    K_rot = np.empty((len(t_u), 3, 3), dtype=np.float64)
    for k in range(len(t_u)):
        W = skew(w_c_u[k])
        K_rot[k] = skew(alpha_c_u[k]) + (W @ W)

    # Initial g_W direction (unit sphere parameterized by 2 angles -> exact |g_W| = 9.80665 m/s^2!)
    g_w_init = np.mean(np.einsum("kij,kj->ki", R_wc_u, -(acc_u @ R_ci.T)), axis=0)
    g_w_init = g_w_init / np.linalg.norm(g_w_init)
    g_theta0 = math.acos(np.clip(g_w_init[2], -1.0, 1.0))
    g_phi0 = math.atan2(g_w_init[1], g_w_init[0])

    def g_from_angles(theta: float, phi: float) -> np.ndarray:
        return 9.80665 * np.array([
            math.sin(theta) * math.cos(phi),
            math.sin(theta) * math.sin(phi),
            math.cos(theta),
        ], dtype=np.float64)

    def acc_residuals(params):
        p_ci = params[0:3]
        g_w = g_from_angles(params[3], params[4])
        b_a = params[5:8]
        lhs = (acc_u - b_a[None, :]) @ R_ci.T
        rhs_lin = np.einsum("kji,kj->ki", R_wc_u, a_wc_u - g_w[None, :])
        rhs_rot = np.einsum("kij,j->ki", K_rot, p_ci)
        return (lhs - (rhs_lin + rhs_rot)).ravel()

    x0_a = np.concatenate([np.zeros(3), [g_theta0, g_phi0], np.zeros(3)])
    lb = [-0.25, -0.25, -0.25, 0.0, -2 * math.pi, -1.5, -1.5, -1.5]
    ub = [ 0.25,  0.25,  0.25, math.pi, 2 * math.pi, 1.5, 1.5, 1.5]
    res_a = least_squares(acc_residuals, x0_a, bounds=(lb, ub), loss="huber", f_scale=0.3, max_nfev=300)
    p_ci = res_a.x[0:3]
    g_w = g_from_angles(res_a.x[3], res_a.x[4])
    b_a = res_a.x[5:8]

    # Evaluate accel fit
    lhs = (acc_u - b_a[None, :]) @ R_ci.T
    rhs = np.einsum("kji,kj->ki", R_wc_u, a_wc_u - g_w[None, :]) + np.einsum("kij,j->ki", K_rot, p_ci)
    a_err = lhs - rhs
    a_rms = float(np.sqrt(np.mean(a_err ** 2)))

    print(f"\n=== STAGE 4: TRANSLATION + GRAVITY + ACCEL BIAS ===")
    print(f"  t_cam_imu (p_CI) [mm] : {[round(float(x*1000), 2) for x in p_ci]}  (norm={np.linalg.norm(p_ci)*1000:.1f} mm)")
    print(f"  |g_W| sanity check    : {np.linalg.norm(g_w):.4f} m/s^2 (expect ~9.81, g_W={np.round(g_w, 3)})")
    print(f"  accel bias [m/s^2]    : {[round(float(x), 4) for x in b_a]}")
    print(f"  accel alignment RMS   : {a_rms:.4f} m/s^2 (per-axis std: {np.std(a_err, axis=0).round(4)} m/s^2)")

    # Build 4x4 T_cam_imu (transforms point from IMU frame to Camera frame)
    T_ci = np.eye(4, dtype=np.float64)
    T_ci[:3, :3] = R_ci
    T_ci[:3, 3] = p_ci

    # Write Kalibr / OpenVINS compatible camchain_imucam_python.yaml
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    d4 = dist.ravel()[:4]
    def row_str(r):
        return "[" + ", ".join(f"{v: .8f}" for v in r) + "]"

    yaml_out = f"""# PineCam (MaixCAM2 + LSM6DSOWTR) Camera-IMU Calibration (Pure-Python Solver)
# Convention matches Kalibr & OpenVINS:
#   T_cam_imu transforms a 3D point from IMU frame I into Camera frame C: P_C = R_CI * P_I + t_CI
#   timeshift_cam_imu satisfies: t_imu = t_cam + timeshift_cam_imu
# Metrics:
#   camera_reproj_rms_px : {cam_info['rms_px']:.4f}
#   gyro_align_rms_deg_s : {g_rms_deg:.3f}
#   accel_align_rms_m_s2 : {a_rms:.4f}
#   gravity_norm_m_s2    : {np.linalg.norm(g_w):.4f}

cam0:
  T_cam_imu:
  - {row_str(T_ci[0])}
  - {row_str(T_ci[1])}
  - {row_str(T_ci[2])}
  - {row_str(T_ci[3])}
  cam_overlaps: []
  camera_model: pinhole
  distortion_coeffs: [{d4[0]:.8f}, {d4[1]:.8f}, {d4[2]:.8f}, {d4[3]:.8f}]
  distortion_model: radtan
  intrinsics: [{fx:.6f}, {fy:.6f}, {cx:.6f}, {cy:.6f}]
  resolution: [{cam_info['width']}, {cam_info['height']}]
  rostopic: /cam0/image_raw
  timeshift_cam_imu: {td:.8f}
"""
    yaml_path = os.path.join(out_dir, "camchain_imucam_python.yaml")
    with open(yaml_path, "w", encoding="utf-8") as f:
        f.write(yaml_out)
    print(f"\n[OK] Saved Kalibr/OpenVINS config -> {yaml_path}")

    # Generate verification plot (gyro + accel 3-axis alignment)
    fig, axes = plt.subplots(3, 2, figsize=(14, 9), sharex=False)
    axis_names = ["Cam X", "Cam Y", "Cam Z"]
    for ch in range(3):
        ax_g = axes[ch, 0]
        ax_g.plot(t_mid, np.degrees(omega_c[:, ch]), label="Visual PnP", alpha=0.8, lw=1.0)
        ax_g.plot(t_mid, np.degrees(w_i_aligned[:, ch]), label="IMU Gyro (aligned)", alpha=0.85, lw=1.0, ls="--")
        ax_g.set_ylabel(f"{axis_names[ch]} [deg/s]")
        ax_g.grid(True, alpha=0.3)
        if ch == 0:
            ax_g.set_title(f"Gyro Alignment (td={td*1000:+.2f} ms, RMS={g_rms_deg:.2f} deg/s)")
            ax_g.legend(loc="upper right", fontsize=8)

        ax_a = axes[ch, 1]
        ax_a.plot(t_u, rhs[:, ch], label="Visual PnP + g_W", alpha=0.85, lw=1.0)
        ax_a.plot(t_u, lhs[:, ch], label="IMU Accel (aligned)", alpha=0.85, lw=1.0, ls="--")
        ax_a.set_ylabel(f"{axis_names[ch]} [m/s^2]")
        ax_a.grid(True, alpha=0.3)
        if ch == 0:
            ax_a.set_title(f"Accel Alignment (t_CI={[round(float(x)*1000,1) for x in p_ci]} mm, RMS={a_rms:.3f} m/s^2)")
            ax_a.legend(loc="upper right", fontsize=8)

    axes[2, 0].set_xlabel("Time [s]")
    axes[2, 1].set_xlabel("Time [s]")
    fig.tight_layout()
    plot_path = os.path.join(out_dir, "cam_imu_alignment_check.png")
    fig.savefig(plot_path, dpi=150)
    plt.close(fig)
    print(f"[OK] Saved alignment plot -> {plot_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
