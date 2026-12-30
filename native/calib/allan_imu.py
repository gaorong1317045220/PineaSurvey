#!/usr/bin/env python3
"""
LSM6DSOWTR Overlapping Allan Deviation Analyzer & Kalibr imu.yaml Generator.
- Accepts imu0.csv (from vio_preview / vio_receiver / EuRoC) or raw 36-byte imu_fifo_reader binary dump
- Computes fast overlapping Allan deviation across log-spaced tau
- Extracts white noise density (tau=1s) and bias random walk (conservative +1/2 slope bound)
- Saves allan_deviation.png and ready-to-use imu_kalibr.yaml (with safety inflation factor)
"""

import argparse
import math
import os
import struct
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

IMU_BIN_STRUCT = struct.Struct("<qIffffff")


def load_imu(path: str):
    ext = os.path.splitext(path)[1].lower()
    if ext in (".bin", ".raw"):
        data = open(path, "rb").read()
        n = len(data) // IMU_BIN_STRUCT.size
        ts = np.empty(n, dtype=np.int64)
        gyro = np.empty((n, 3), dtype=np.float64)
        acc = np.empty((n, 3), dtype=np.float64)
        for i in range(n):
            s_ts, _, ax, ay, az, gx, gy, gz = IMU_BIN_STRUCT.unpack_from(data, i * IMU_BIN_STRUCT.size)
            ts[i] = s_ts
            acc[i] = (ax, ay, az)
            gyro[i] = (gx, gy, gz)
        return ts, gyro, acc

    # CSV: either our imu0.csv (#timestamp_ns,hw_ts_25us,wx,wy,wz,ax,ay,az) or EuRoC (#timestamp [ns],wx,wy,wz,ax,ay,az)
    arr = np.loadtxt(path, delimiter=",", comments="#")
    if arr.ndim == 1:
        arr = arr.reshape(1, -1)
    ts = arr[:, 0].astype(np.int64)
    if arr.shape[1] >= 8:
        gyro = arr[:, 2:5]
        acc = arr[:, 5:8]
    elif arr.shape[1] == 7:
        gyro = arr[:, 1:4]
        acc = arr[:, 4:7]
    else:
        raise ValueError(f"Unexpected CSV column count: {arr.shape[1]}")
    return ts, gyro, acc


def overlapping_allan_dev(signal: np.ndarray, dt: float, num_points: int = 60):
    """Fast O(N) overlapping Allan deviation via cumulative sum (integrated angle/velocity)."""
    n = len(signal)
    max_m = max(2, n // 4)
    ms = np.unique(np.logspace(0, math.log10(max_m), num_points).astype(np.int64))
    ms = ms[(ms >= 1) & (2 * ms < n)]
    theta = np.concatenate(([0.0], np.cumsum(signal) * dt))
    taus = ms * dt
    adevs = np.empty(len(ms), dtype=np.float64)
    for idx, m in enumerate(ms):
        diff = theta[2 * m :] - 2.0 * theta[m:-m] + theta[: -2 * m]
        tau = m * dt
        adevs[idx] = math.sqrt(0.5 * float(np.mean(diff * diff)) / (tau * tau))
    return taus, adevs


def estimate_noise_params(taus: np.ndarray, adevs: np.ndarray):
    """
    Estimate white noise N (at tau=1s on -1/2 slope) and random walk K (conservative bound).
    """
    # White noise density N: median of sigma(tau) * sqrt(tau) in short-tau region (0.05s..1.0s)
    short_mask = (taus >= max(taus[0], 0.02)) & (taus <= min(taus[-1], 2.0))
    if not np.any(short_mask):
        short_mask = np.arange(len(taus)) < max(3, len(taus) // 3)
    white_noise = float(np.median(adevs[short_mask] * np.sqrt(taus[short_mask])))

    # Bias instability minimum & conservative random walk bound K = sigma(tau_rw) * sqrt(3 / tau_rw)
    min_idx = int(np.argmin(adevs))
    # Look at right side of minimum if long enough, else use minimum point conservatively
    if min_idx < len(taus) - 2:
        right = slice(min_idx + 1, len(taus))
        random_walk = float(np.median(adevs[right] * np.sqrt(3.0 / taus[right])))
    else:
        random_walk = float(adevs[min_idx] * math.sqrt(3.0 / max(taus[min_idx], 1e-3)))
    return white_noise, random_walk, float(taus[min_idx]), float(adevs[min_idx])


def main() -> int:
    ap = argparse.ArgumentParser(description="Compute Allan Deviation & generate Kalibr imu.yaml")
    ap.add_argument("input", help="Static IMU file (imu0.csv or raw .bin from imu_fifo_reader)")
    ap.add_argument("--out-dir", default="", help="Output directory for plot & imu_kalibr.yaml")
    ap.add_argument("--inflate", type=float, default=5.0, help="Safety inflation multiplier for Kalibr/OpenVINS (default 5x)")
    args = ap.parse_args()

    out_dir = args.out_dir or os.path.dirname(os.path.abspath(args.input))
    os.makedirs(out_dir, exist_ok=True)

    ts, gyro, acc = load_imu(args.input)
    if len(ts) < 200:
        print(f"[allan] Too few samples ({len(ts)}). Record at least 10 minutes (ideally 1-2 hours) static.", file=sys.stderr)
        return 1

    dts = np.diff(ts) * 1e-9
    dt = float(np.median(dts))
    rate_hz = 1.0 / dt
    dur_s = float((ts[-1] - ts[0]) * 1e-9)
    print(f"[allan] Loaded {len(ts)} samples, duration={dur_s:.1f}s ({dur_s/60.0:.2f} min), rate={rate_hz:.2f} Hz")
    if dur_s < 600.0:
        print("[allan] WARNING: Recording < 10 min; bias random walk estimate is only a rough upper bound. For final Kalibr, record 1-2 hours static.")

    g_wn, g_rw = [], []
    a_wn, a_rw = [], []
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12, 5))
    labels = ["X", "Y", "Z"]

    for i in range(3):
        tg, ag = overlapping_allan_dev(gyro[:, i], dt)
        wn, rw, _, _ = estimate_noise_params(tg, ag)
        g_wn.append(wn)
        g_rw.append(rw)
        ax1.loglog(tg, ag, label=f"Gyro {labels[i]} (N={wn:.2e})")

        ta, aa = overlapping_allan_dev(acc[:, i], dt)
        wn_a, rw_a, _, _ = estimate_noise_params(ta, aa)
        a_wn.append(wn_a)
        a_rw.append(rw_a)
        ax2.loglog(ta, aa, label=f"Acc {labels[i]} (N={wn_a:.2e})")

    ax1.set_title("LSM6DSOWTR Gyroscope Allan Deviation")
    ax1.set_xlabel("Averaging time tau [s]")
    ax1.set_ylabel("ADEV [rad/s]")
    ax1.grid(True, which="both", alpha=0.35)
    ax1.legend()

    ax2.set_title("LSM6DSOWTR Accelerometer Allan Deviation")
    ax2.set_xlabel("Averaging time tau [s]")
    ax2.set_ylabel("ADEV [m/s^2]")
    ax2.grid(True, which="both", alpha=0.35)
    ax2.legend()

    fig.tight_layout()
    plot_path = os.path.join(out_dir, "allan_deviation.png")
    fig.savefig(plot_path, dpi=150)
    plt.close(fig)

    # Take worst-axis (max) and apply safety inflation
    g_n_raw, g_rw_raw = max(g_wn), max(g_rw)
    a_n_raw, a_rw_raw = max(a_wn), max(a_rw)
    inf = args.inflate

    yaml_text = f"""# Kalibr / OpenVINS IMU noise model for PineCam (LSM6DSOWTR @ {rate_hz:.1f} Hz)
# Computed from {os.path.basename(args.input)} ({dur_s:.1f}s), worst-axis raw * {inf:.1f}x safety factor
# Raw measured worst-axis:
#   gyro_noise_density:  {g_n_raw:.6e}  [rad / s / sqrt(Hz)]
#   gyro_random_walk:    {g_rw_raw:.6e}  [rad / s^2 / sqrt(Hz)]
#   accel_noise_density: {a_n_raw:.6e}  [m / s^2 / sqrt(Hz)]
#   accel_random_walk:   {a_rw_raw:.6e}  [m / s^3 / sqrt(Hz)]

rostopic: /imu0
update_rate: {rate_hz:.2f}

accelerometer_noise_density: {a_n_raw * inf:.6e}
accelerometer_random_walk:   {a_rw_raw * inf:.6e}
gyroscope_noise_density:     {g_n_raw * inf:.6e}
gyroscope_random_walk:       {g_rw_raw * inf:.6e}
"""
    yaml_path = os.path.join(out_dir, "imu_kalibr.yaml")
    with open(yaml_path, "w", encoding="utf-8") as f:
        f.write(yaml_text)

    print(f"[allan] Saved plot -> {plot_path}")
    print(f"[allan] Saved YAML -> {yaml_path}")
    print(yaml_text)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
