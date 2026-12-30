#!/usr/bin/env python3
"""
Laser-Camera Extrinsic Calibration Tool for PineCam + Motian L1-40.
Fits the 3D laser ray in the camera frame:
    P_c(d) = p0 + d * u_hat   (where d is measured L1-40 distance in meters)

Workflow (requires zero extra hardware beyond a flat chessboard + your PineCam):
  1) Calibrate camera intrinsics once (from Kalibr camchain.yaml OR run --calibrate-cam on chessboard images)
  2) Record/collect 6-10 static pairs at different distances (0.4m .. 3.5m) with the laser dot hitting the flat chessboard plane:
       - Save frames & distances directly via --capture-dir (or feed a recorded .pvio / folder of PNGs + distances.csv)
  3) Run this script:
       - Detects chessboard pose (solvePnP) -> exact 3D board plane n^T P + c = 0
       - Auto-detects brightest laser spot inside the chessboard (or click to confirm in GUI)
       - Intersects undistorted camera ray with board plane -> 3D point P_i
       - Solves 3D least-squares fit P_i = p0 + d_i * u_hat -> outputs laser_camera_calib.json!
"""

import argparse
import csv
import json
import math
import os
import re
import sys
from typing import List, Optional, Tuple

import cv2
import numpy as np


def load_intrinsics_json(path: str):
    with open(path, "r", encoding="utf-8") as f:
        d = json.load(f)
    K = np.array(d["K"], dtype=np.float64)
    dist = np.array(d["dist"], dtype=np.float64)
    return K, dist


def load_intrinsics_kalibr_yaml(path: str):
    """Minimal parser for Kalibr camchain.yaml (no PyYAML dependency)."""
    txt = open(path, "r", encoding="utf-8").read()
    m_int = re.search(r"intrinsics:\s*\[([^\]]+)\]", txt)
    m_dist = re.search(r"distortion_coeffs:\s*\[([^\]]+)\]", txt)
    if not m_int or not m_dist:
        raise ValueError(f"Could not parse intrinsics/distortion_coeffs from {path}")
    fx, fy, cx, cy = [float(x.strip()) for x in m_int.group(1).split(",")]
    dist = np.array([float(x.strip()) for x in m_dist.group(1).split(",")], dtype=np.float64)
    K = np.array([[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]], dtype=np.float64)
    return K, dist


def calibrate_camera_from_chessboard(img_paths: List[str], cols: int, rows: int, square_m: float, out_json: str):
    objp = np.zeros((rows * cols, 3), np.float32)
    objp[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * square_m
    objpoints, imgpoints = [], []
    img_size = None
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 1e-4)

    for p in img_paths:
        img = cv2.imread(p, cv2.IMREAD_GRAYSCALE)
        if img is None:
            continue
        img_size = (img.shape[1], img.shape[0])
        ok, corners = cv2.findChessboardCorners(img, (cols, rows), None)
        if ok:
            corners2 = cv2.cornerSubPix(img, corners, (11, 11), (-1, -1), criteria)
            objpoints.append(objp)
            imgpoints.append(corners2)

    if len(objpoints) < 8:
        raise RuntimeError(f"Only detected chessboard in {len(objpoints)} images (need >= 8).")

    rms, K, dist, _, _ = cv2.calibrateCamera(objpoints, imgpoints, img_size, None, None)
    out = {
        "width": img_size[0],
        "height": img_size[1],
        "rms_px": float(rms),
        "K": K.tolist(),
        "dist": dist.ravel().tolist(),
    }
    with open(out_json, "w", encoding="utf-8") as f:
        json.dump(out, f, indent=2)
    print(f"[cam] Calibrated on {len(objpoints)}/{len(img_paths)} frames, RMS={rms:.4f} px -> {out_json}")
    return K, dist


def detect_bright_spot_in_quad(gray: np.ndarray, quad_pts: np.ndarray) -> Tuple[float, float, float]:
    """Find brightest compact spot inside the chessboard polygon (sub-pixel centroid)."""
    mask = np.zeros(gray.shape, dtype=np.uint8)
    hull = cv2.convexHull(quad_pts.astype(np.int32))
    cv2.fillConvexPoly(mask, hull, 255)
    masked = cv2.bitwise_and(gray, gray, mask=mask)
    blur = cv2.GaussianBlur(masked, (5, 5), 0)
    _, max_val, _, max_loc = cv2.minMaxLoc(blur)
    cx, cy = max_loc
    # Subpixel weighted centroid in 7x7 window around peak
    x0, x1 = max(0, cx - 3), min(gray.shape[1], cx + 4)
    y0, y1 = max(0, cy - 3), min(gray.shape[0], cy + 4)
    patch = gray[y0:y1, x0:x1].astype(np.float64)
    thresh = max(float(patch.min()), float(patch.max()) - 25.0)
    w = np.maximum(0.0, patch - thresh)
    if w.sum() > 0:
        ys, xs = np.mgrid[y0:y1, x0:x1]
        u = float((xs * w).sum() / w.sum())
        v = float((ys * w).sum() / w.sum())
    else:
        u, v = float(cx), float(cy)
    return u, v, float(max_val)


def ray_plane_intersect(u: float, v: float, K: np.ndarray, dist: np.ndarray, rvec: np.ndarray, tvec: np.ndarray) -> np.ndarray:
    """Intersect undistorted camera ray through pixel (u, v) with board plane (Z_board = 0)."""
    pt_norm = cv2.undistortPoints(np.array([[[u, v]]], dtype=np.float64), K, dist)
    xn, yn = float(pt_norm[0, 0, 0]), float(pt_norm[0, 0, 1])
    ray = np.array([xn, yn, 1.0], dtype=np.float64)

    R, _ = cv2.Rodrigues(rvec)
    n_c = R[:, 2]  # Board +Z normal in camera frame
    p_board_c = tvec.ravel()
    denom = float(np.dot(n_c, ray))
    if abs(denom) < 1e-6:
        raise ValueError("Ray is parallel to board plane")
    lam = float(np.dot(n_c, p_board_c) / denom)
    return lam * ray


from scipy.optimize import least_squares

def fit_laser_ray(distances_m: np.ndarray, points_c: np.ndarray,
                  uvs: Optional[np.ndarray] = None, K: Optional[np.ndarray] = None, dist: Optional[np.ndarray] = None):
    """
    Fit P_c(d) = p0 + d * u_hat with ||u_hat|| = 1.
    If image spot pixels (uvs, K, dist) are provided, jointly refines (p0, u_hat)
    to minimize both 2D pixel crosshair error (near+far parallax accuracy) and 3D ray error.
    """
    d = np.asarray(distances_m, dtype=np.float64)
    P = np.asarray(points_c, dtype=np.float64)  # (N, 3)
    if len(d) < 3:
        raise ValueError("Need at least 3 samples at distinct distances")

    # 1) Unconstrained linear fit P ~ a + d * b for initialization & scale check
    A = np.column_stack([np.ones_like(d), d])
    sol, _, _, _ = np.linalg.lstsq(A, P, rcond=None)
    b = sol[1]
    scale_est = float(np.linalg.norm(b))
    u_hat = b / scale_est
    p0 = np.mean(P - d[:, None] * u_hat[None, :], axis=0)

    # 2) Joint 2D pixel + 3D depth refinement (greatly improves near-distance crosshair accuracy!)
    if uvs is not None and K is not None and dist is not None:
        uvs_arr = np.asarray(uvs, dtype=np.float64)
        # Parameterize u_hat via 2 angles around +Z (ux/uz, uy/uz) + p0 (3) = 5 params
        x0 = np.array([p0[0], p0[1], p0[2], u_hat[0] / u_hat[2], u_hat[1] / u_hat[2]], dtype=np.float64)
        z_vec = np.zeros((3, 1), dtype=np.float64)

        def residuals(x):
            p = x[0:3]
            u_raw = np.array([x[3], x[4], 1.0], dtype=np.float64)
            u_unit = u_raw / np.linalg.norm(u_raw)
            Pc = p[None, :] + d[:, None] * u_unit[None, :]
            proj, _ = cv2.projectPoints(Pc.reshape(-1, 1, 3), z_vec, z_vec, K, dist)
            err_px = (proj.reshape(-1, 2) - uvs_arr).ravel()  # weight: 1 px
            err_3d = ((Pc - P) * 100.0).ravel()               # weight: 10 mm == 1 px
            return np.concatenate([err_px, err_3d])

        res_opt = least_squares(residuals, x0, loss="huber", f_scale=1.5, max_nfev=300)
        p0 = res_opt.x[0:3]
        u_raw = np.array([res_opt.x[3], res_opt.x[4], 1.0], dtype=np.float64)
        u_hat = u_raw / np.linalg.norm(u_raw)

    pred = p0[None, :] + d[:, None] * u_hat[None, :]
    err_vec = P - pred
    err_mm = np.linalg.norm(err_vec, axis=1) * 1000.0
    rms_mm = float(np.sqrt(np.mean(err_mm ** 2)))

    axial_offset_m = float(np.dot(p0, u_hat))
    baseline_perp_m = p0 - axial_offset_m * u_hat

    out = {
        "p0_m": p0.tolist(),
        "u_hat": u_hat.tolist(),
        "baseline_perp_m": baseline_perp_m.tolist(),
        "axial_offset_m": axial_offset_m,
        "unconstrained_scale_check": scale_est,
        "rms_3d_mm": rms_mm,
        "max_3d_mm": float(np.max(err_mm)),
        "residuals_mm": [round(float(x), 3) for x in err_mm],
    }
    if uvs is not None and K is not None and dist is not None:
        proj, _ = cv2.projectPoints(pred.reshape(-1, 1, 3), np.zeros((3, 1)), np.zeros((3, 1)), K, dist)
        px_errs = np.linalg.norm(proj.reshape(-1, 2) - np.asarray(uvs, dtype=np.float64), axis=1)
        out["rms_px"] = float(np.sqrt(np.mean(px_errs ** 2)))
        out["residuals_px"] = [round(float(x), 2) for x in px_errs]
    return out


def main() -> int:
    ap = argparse.ArgumentParser(description="Laser-Camera Extrinsic Calibration for PineCam + L1-40")
    ap.add_argument("--samples-csv", default="", help="CSV with columns: image_path,distance_mm[,spot_u,spot_v]")
    ap.add_argument("--intrinsics", default="", help="Camera intrinsics (.json or Kalibr camchain.yaml)")
    ap.add_argument("--cols", type=int, default=9, help="Chessboard inner corners (columns)")
    ap.add_argument("--rows", type=int, default=6, help="Chessboard inner corners (rows)")
    ap.add_argument("--square-mm", type=float, default=25.0, help="Chessboard square size in mm")
    ap.add_argument("--out", default="laser_camera_calib.json", help="Output calibration JSON")
    ap.add_argument("--self-test", action="store_true", help="Run synthetic geometry self-test to verify solver accuracy")
    args = ap.parse_args()

    if args.self_test:
        # Synthetic test: true p0=[0.035, -0.015, 0.010]m, laser tilted 1.5 deg in X and -0.8 deg in Y
        true_p0 = np.array([0.035, -0.015, 0.010])
        u = np.array([math.sin(math.radians(1.5)), math.sin(math.radians(-0.8)), 1.0])
        true_u = u / np.linalg.norm(u)
        ds = np.array([0.4, 0.8, 1.2, 1.8, 2.5, 3.5])
        rng = np.random.default_rng(42)
        pts = true_p0[None, :] + ds[:, None] * true_u[None, :] + rng.normal(0.0, 0.0008, size=(len(ds), 3))
        res = fit_laser_ray(ds, pts)
        ang_err = math.degrees(math.acos(np.clip(np.dot(true_u, np.array(res["u_hat"])), -1.0, 1.0)))
        p0_err_mm = float(np.linalg.norm(true_p0 - np.array(res["p0_m"])) * 1000.0)
        assert ang_err < 0.1 and p0_err_mm < 2.0 and res["rms_3d_mm"] < 2.0, (ang_err, p0_err_mm, res)
        print(f"[PASS] Laser ray solver self-test: ang_err={ang_err:.4f} deg, p0_err={p0_err_mm:.2f} mm, rms={res['rms_3d_mm']:.2f} mm")
        return 0

    if not args.samples_csv or not args.intrinsics:
        ap.error("Provide --samples-csv and --intrinsics (or run --self-test)")

    K, dist = (
        load_intrinsics_kalibr_yaml(args.intrinsics)
        if args.intrinsics.endswith((".yaml", ".yml"))
        else load_intrinsics_json(args.intrinsics)
    )

    square_m = args.square_mm / 1000.0
    objp = np.zeros((args.rows * args.cols, 3), np.float64)
    objp[:, :2] = np.mgrid[0 : args.cols, 0 : args.rows].T.reshape(-1, 2) * square_m
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 1e-4)

    base_dir = os.path.dirname(os.path.abspath(args.samples_csv))
    dists_m = []
    pts_c = []

    with open(args.samples_csv, "r", encoding="utf-8") as f:
        reader = csv.DictReader(row for row in f if not row.strip().startswith("#"))
        for row in reader:
            img_p = row["image_path"].strip()
            if not os.path.isabs(img_p):
                img_p = os.path.join(base_dir, img_p)
            dist_mm = float(row["distance_mm"])
            gray = cv2.imread(img_p, cv2.IMREAD_GRAYSCALE)
            if gray is None:
                print(f"[laser-calib] skip missing image: {img_p}")
                continue
            ok, corners2 = cv2.findChessboardCornersSB(gray, (args.cols, args.rows), cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY)
            if not ok:
                print(f"[laser-calib] chessboard not found in {img_p}")
                continue
            ok_pnp, rvec, tvec = cv2.solvePnP(objp, corners2.astype(np.float64), K, dist, flags=cv2.SOLVEPNP_IPPE)
            if not ok_pnp:
                continue

            if row.get("spot_u") and row.get("spot_v"):
                u, v = float(row["spot_u"]), float(row["spot_v"])
            else:
                u, v, peak = detect_bright_spot_in_quad(gray, corners2.reshape(-1, 2))
                print(f"[laser-calib] {os.path.basename(img_p)}: auto spot=({u:.1f},{v:.1f}) peak={peak:.0f} d={dist_mm:.0f}mm")

            P_c = ray_plane_intersect(u, v, K, dist, rvec, tvec)
            dists_m.append(dist_mm / 1000.0)
            pts_c.append(P_c)

    res = fit_laser_ray(np.array(dists_m), np.array(pts_c))
    res["num_samples"] = len(dists_m)
    with open(args.out, "w", encoding="utf-8") as f:
        json.dump(res, f, indent=2)
    print(f"[laser-calib] Solved on {len(dists_m)} samples: RMS={res['rms_3d_mm']:.2f} mm, max={res['max_3d_mm']:.2f} mm -> {args.out}")
    print(json.dumps(res, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
