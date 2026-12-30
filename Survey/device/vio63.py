#!/usr/bin/env python3
"""
Real-time on-board Local VIO Bridge & Live 2D Floorplan Mini-Map Renderer for PineCam (AX630C).
Spawns the native ARM64 C++ binary `/root/vio_capture/local_vio/pinecam_vio_node --stream`
and streams live 208Hz IMU + camera JPEG packets over stdin, receiving real-time 6-DoF poses
over stdout to project L1-40 laser hits and draw a live 2D floorplan directly on the screen!
"""

import collections
import math
import os
import queue
import struct
import subprocess
import threading
import time
from typing import Optional

VIO_BIN = "/root/vio_capture/local_vio/pinecam_vio_node"
VIO_CFG = "/root/vio_capture/local_vio/estimator_config_board.yaml"

PKT_HEADER = struct.Struct("<4sB3xqI")
IMG_HEADER = struct.Struct("<HHIII")
LASER_SAMPLE = struct.Struct("<qiiBBH")
PKT_IMU = 1
PKT_LASER = 4
PKT_IMG_JPEG = 5


def quat_xyzw_to_rotmat(qx: float, qy: float, qz: float, qw: float):
    """Return 3x3 rotation matrix (list of 3 lists) from unit quaternion (x, y, z, w)."""
    xx, yy, zz = qx * qx, qy * qy, qz * qz
    xy, xz, yz = qx * qy, qx * qz, qy * qz
    wx, wy, wz = qw * qx, qw * qy, qw * qz
    return (
        (1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)),
        (2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)),
        (2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)),
    )


def mat3_mul_vec3(R, v):
    return (
        R[0][0] * v[0] + R[0][1] * v[1] + R[0][2] * v[2],
        R[1][0] * v[0] + R[1][1] * v[1] + R[1][2] * v[2],
        R[2][0] * v[0] + R[2][1] * v[1] + R[2][2] * v[2],
    )


def mat3_mul_mat3(A, B):
    return tuple(
        tuple(A[r][0] * B[0][c] + A[r][1] * B[1][c] + A[r][2] * B[2][c] for c in range(3))
        for r in range(3)
    )


class LiveLocalVIO:
    """Non-blocking wrapper around native ARM64 pinecam_vio_node --stream."""

    def __init__(self, calib: dict, session_dir: Optional[str] = None, cam_stride: int = 2, max_vio_hz: float = 15.5):
        self.calib = calib
        self.session_dir = session_dir
        self.cam_stride = cam_stride
        self.min_frame_dt_ns = int(1e9 / max(1.0, max_vio_hz))
        self._last_fed_ts_ns = 0

        # Extrinsics from board_calib.json (R_ic, p_ic, p0_m, u_hat)
        self.R_ic = calib.get("R_ic") or ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
        self.p_ic = calib.get("p_ic") or (0.0, 0.0, 0.0)
        self.p0_c = calib.get("p0_m") or (-0.0125, -0.0226, 0.0497)
        self.u_c = calib.get("u_hat") or (0.0434, -0.0535, 0.9976)

        self._lock = threading.Lock()
        self._proc: Optional[subprocess.Popen] = None
        self._in_q: "queue.Queue[bytes | None]" = queue.Queue(maxsize=96)
        self._stop = threading.Event()
        self._wr_thread: Optional[threading.Thread] = None
        self._rd_thread: Optional[threading.Thread] = None
        self._traj_fp = None

        # Live state
        self.initialized = False
        self.pose_count = 0
        self.path_len_m = 0.0
        self.last_proc_ms = 0.0
        self.last_n_slam = 0
        self.last_p_wc = (0.0, 0.0, 0.0)
        self.last_R_wc = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
        self.last_pose_wall = 0.0
        self.health_warn = False
        self._last_pose_ts = 0.0

        # 2D map buffers (downsampled cleanly for fast HUD drawing)
        self.traj_xy = collections.deque(maxlen=450)
        self.wall_xy = collections.deque(maxlen=700)
        self._last_traj_pt = None
        self._img_counter = 0
        self.base_ns63=None
        self.poses63=collections.deque(maxlen=260)
        self.ranges63=collections.deque(maxlen=400)
        self.epoch63=0
        from health63 import PoseGuard
        self.guard63=PoseGuard()

    @staticmethod
    def is_available() -> bool:
        return os.path.isfile(VIO_BIN) and os.path.isfile(VIO_CFG)

    def start(self) -> bool:
        if not self.is_available():
            return False
        self._stop.clear()
        if self.session_dir:
            try:
                self._traj_fp = open(os.path.join(self.session_dir, "vio_board_traj.txt"), "w", buffering=8192)
                self._traj_fp.write("# timestamp(s) tx ty tz qx qy qz qw\n")
            except Exception:
                self._traj_fp = None

        # Pin VIO to CPU core 1 at nice +5 so core 0 keeps 30Hz camera + 208Hz IMU 100% drop-free
        cmd = [VIO_BIN, VIO_CFG, "--stream", "--cam-stride", "1"]
        if os.path.exists("/usr/bin/taskset"):
            cmd = ["/usr/bin/taskset", "-c", "1", "/usr/bin/nice", "-n", "5"] + cmd
        elif os.path.exists("/usr/bin/nice"):
            cmd = ["/usr/bin/nice", "-n", "5"] + cmd
        self._proc = subprocess.Popen(
            cmd,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            bufsize=0,
        )
        self._wr_thread = threading.Thread(target=self._writer_loop, name="vio-in", daemon=True)
        self._rd_thread = threading.Thread(target=self._reader_loop, name="vio-out", daemon=True)
        self._wr_thread.start()
        self._rd_thread.start()
        return True

    def feed_imu(self, first_ts_ns: int, payload: bytes):
        if self._stop.is_set() or self._proc is None:
            return
        pkt = PKT_HEADER.pack(b"PVIO", PKT_IMU, first_ts_ns, len(payload)) + payload
        try:
            self._in_q.put_nowait(pkt)
        except queue.Full:
            pass

    def feed_laser(self, ts_ns: int, dist_mm: int, seq: int, src: int, flags: int, quality: int):
        """Stream synchronized L1-40 1D laser measurement into pinecam_vio_node EKF UpdaterLaser."""
        if self._stop.is_set() or self._proc is None or dist_mm < 250 or dist_mm > 12000:
            return
        if flags!=2:
            with self._lock:
                self.ranges63.append((ts_ns,dist_mm))
        payload = LASER_SAMPLE.pack(ts_ns, dist_mm, seq, src, flags, quality)
        pkt = PKT_HEADER.pack(b"PVIO", PKT_LASER, ts_ns, len(payload)) + payload
        try:
            self._in_q.put_nowait(pkt)
        except queue.Full:
            pass

    def feed_img(self, ts_ns: int, seq: int, w: int, h: int, exp_us: int, gain: int, jpg_bytes: bytes):
        if self._stop.is_set() or self._proc is None:
            return
        self._img_counter += 1
        # Adaptive time-based throttle: keeps VIO at ~15Hz whether camera runs at 30Hz or dips to 15Hz with AI audio
        if self._last_fed_ts_ns > 0 and (ts_ns - self._last_fed_ts_ns) < self.min_frame_dt_ns:
            return
        # Drop frame if queue is backed up so IMU stream stays 100% lossless & zero-lag
        if self._in_q.qsize() > 64:
            return
        self._last_fed_ts_ns = ts_ns
        hdr = IMG_HEADER.pack(w, h, seq, exp_us, gain)
        body = hdr + jpg_bytes
        pkt = PKT_HEADER.pack(b"PVIO", PKT_IMG_JPEG, ts_ns, len(body)) + body
        try:
            self._in_q.put_nowait(pkt)
        except queue.Full:
            pass

    def add_laser_hit(self, dist_mm: int, beam_pitch_deg: float, is_wall_tagged: bool):
        """Project a valid wall-zone laser hit into the live VIO 2D map."""
        if not self.initialized or dist_mm < 250 or dist_mm > 16000:
            return
        if not is_wall_tagged and abs(beam_pitch_deg) > 15.0:
            return
        d_m = dist_mm * 0.001
        pc = (
            self.p0_c[0] + d_m * self.u_c[0],
            self.p0_c[1] + d_m * self.u_c[1],
            self.p0_c[2] + d_m * self.u_c[2],
        )
        with self._lock:
            if not self.initialized or self.health_warn or (time.monotonic() - self.last_pose_wall) > 1.0:
                return
            rw = mat3_mul_vec3(self.last_R_wc, pc)
            wx = self.last_p_wc[0] + rw[0]
            wy = self.last_p_wc[1] + rw[1]
            # Mild spatial decimation (keep points >= 6cm apart from previous point)
            if self.wall_xy:
                lx, ly = self.wall_xy[-1]
                if (wx - lx) * (wx - lx) + (wy - ly) * (wy - ly) < 0.0036:
                    return
            self.wall_xy.append((wx, wy))

    def _writer_loop(self):
        proc = self._proc
        if proc is None or proc.stdin is None:
            return
        try:
            while not self._stop.is_set():
                item = self._in_q.get()
                if item is None:
                    break
                if self.base_ns63 is None:
                    h=PKT_HEADER.unpack_from(item)
                    if h[1] in (1,2,4,5): self.base_ns63=h[2]
                proc.stdin.write(item)
                proc.stdin.flush()
        except Exception:
            pass

    def _reader_loop(self):
        proc = self._proc
        if proc is None or proc.stdout is None:
            return
        try:
            for raw_line in proc.stdout:
                if self._stop.is_set():
                    break
                if not raw_line.startswith(b"POSE "):
                    continue
                parts = raw_line.decode("ascii", errors="ignore").split()
                if len(parts) < 11:
                    continue
                ts = float(parts[1])
                px, py, pz = float(parts[2]), float(parts[3]), float(parts[4])
                qx, qy, qz, qw = float(parts[5]), float(parts[6]), float(parts[7]), float(parts[8])
                n_slam = int(parts[9])
                proc_ms = float(parts[10])

                if self._traj_fp is not None:
                    self._traj_fp.write(f"{ts:.6f} {px:.6f} {py:.6f} {pz:.6f} {qx:.6f} {qy:.6f} {qz:.6f} {qw:.6f}\n")

                R_wi = quat_xyzw_to_rotmat(qx, qy, qz, qw)
                R_wc = mat3_mul_mat3(R_wi, self.R_ic)
                off_w = mat3_mul_vec3(R_wi, self.p_ic)
                p_wc = (px + off_w[0], py + off_w[1], pz + off_w[2])

                if not self.guard63.update(ts-1700000000.,p_wc):
                    with self._lock:
                        self.health_warn=True
                    continue
                with self._lock:
                    self.initialized = True
                    self.pose_count += 1
                    self.last_proc_ms = proc_ms
                    self.last_n_slam = n_slam
                    self.last_p_wc = p_wc
                    self.last_R_wc = R_wc
                    self.last_pose_wall = time.monotonic()
                    if self.base_ns63 is not None:
                        self.last_frame_ns63=self.base_ns63+round((ts-1700000000.)*1e9)

                    if self._last_traj_pt is None:
                        self._last_traj_pt = (p_wc[0], p_wc[1])
                        self._last_pose_ts = ts
                        self.traj_xy.append(self._last_traj_pt)
                    else:
                        dx = p_wc[0] - self._last_traj_pt[0]
                        dy = p_wc[1] - self._last_traj_pt[1]
                        step = math.hypot(dx, dy)
                        dt_p = max(0.03, ts - self._last_pose_ts)
                        if step > 0.85 or (step / dt_p) > 4.5:
                            if not self.health_warn: self.epoch63+=1
                            self.health_warn = True
                        elif step >= 0.04:
                            self.health_warn = False
                            self.path_len_m += step
                            self._last_traj_pt = (p_wc[0], p_wc[1])
                            self._last_pose_ts = ts
                            self.traj_xy.append(self._last_traj_pt)
                    if self.base_ns63 is not None:
                        self.poses63.append((self.last_frame_ns63,p_wc,R_wc,self.health_warn,self.epoch63))
        except Exception:
            pass

    def snapshot(self):
        with self._lock:
            return (
                self.initialized,
                self.path_len_m,
                self.last_proc_ms,
                self.last_n_slam,
                list(self.traj_xy),
                list(self.wall_xy),
            )

    def stop(self):
        self._stop.set()
        try:
            self._in_q.put_nowait(None)
        except queue.Full:
            pass
        if self._proc is not None:
            try:
                if self._proc.stdin:
                    self._proc.stdin.close()
                self._proc.wait(timeout=1.5)
            except Exception:
                try:
                    self._proc.kill()
                except Exception:
                    pass
            self._proc = None
        if self._traj_fp is not None:
            try:
                self._traj_fp.flush()
                self._traj_fp.close()
            except Exception:
                pass
            self._traj_fp = None


def draw_live_minimap(hud, rect: tuple, vio: LiveLocalVIO, colors: dict, use_zh: bool = True, fullscreen: bool = False):
    """Render sleek CAD-style live VIO trajectory + projected L1-40 laser wall map inside `rect = (x, y, w, h)`."""
    rx, ry, rw, rh = rect
    inited, path_m, proc_ms, n_slam, traj, walls = vio.snapshot()

    border_col = colors["cyan"] if inited else colors["yellow"]
    hud.draw_rect(rx, ry, rw, rh, colors["bg"], thickness=-1)
    hud.draw_rect(rx, ry, rw, rh, border_col, thickness=1)

    hdr_h = 26 if fullscreen else 22
    hud.draw_line(rx + 1, ry + hdr_h, rx + rw - 2, ry + hdr_h, border_col, thickness=1)

    if not inited:
        lbl = "本地VIO初始化中..." if use_zh else "LOCAL VIO INIT..."
        hud.draw_string(rx + 8, ry + (rh // 2 - 8), lbl, colors["yellow"], scale=0.72 if not fullscreen else 0.92)
        return

    hdr_txt = (
        f"实时户型 · {path_m:.1f}m | 墙点:{len(walls)} ({proc_ms:.0f}ms)"
        if fullscreen
        else f"VIO {path_m:.1f}m · {proc_ms:.0f}ms"
    )
    hud.draw_string(rx + 7, ry + 3, hdr_txt, colors["cyan"], scale=0.78 if fullscreen else 0.60)

    # Compute metric bounding box with minimum 4.5m span
    xs = [p[0] for p in traj] + [p[0] for p in walls]
    ys = [p[1] for p in traj] + [p[1] for p in walls]
    if not xs:
        return
    xmin, xmax = min(xs), max(xs)
    ymin, ymax = min(ys), max(ys)
    span_x = max(4.5, (xmax - xmin) * 1.18)
    span_y = max(4.5, (ymax - ymin) * 1.18)
    cx = 0.5 * (xmin + xmax)
    cy = 0.5 * (ymin + ymax)

    pad = 10
    pw = max(20, rw - 2 * pad)
    ph = max(20, rh - hdr_h - 2 * pad)
    scale = min(pw / span_x, ph / span_y)
    ox = rx + rw * 0.5
    oy = ry + hdr_h + (rh - hdr_h) * 0.5

    def to_px(x: float, y: float):
        px = int(ox + (x - cx) * scale)
        py = int(oy - (y - cy) * scale)
        return px, py

    # Subtle 1m crosshair origin ticks
    gx0, gy0 = to_px(0.0, 0.0)
    if rx + 6 < gx0 < rx + rw - 6 and ry + hdr_h + 6 < gy0 < ry + rh - 6:
        hud.draw_line(gx0 - 5, gy0, gx0 + 5, gy0, colors["yellow"], thickness=1)
        hud.draw_line(gx0, gy0 - 5, gx0, gy0 + 5, colors["yellow"], thickness=1)

    # Draw laser wall points (coral/red)
    pt_r = 2 if fullscreen else 1
    for wx, wy in walls:
        px, py = to_px(wx, wy)
        if rx + 2 < px < rx + rw - 2 and ry + hdr_h + 2 < py < ry + rh - 2:
            hud.draw_circle(px, py, pt_r, colors["coral"], thickness=-1)

    # Draw VIO trajectory polyline (cyan)
    if len(traj) >= 2:
        prev = to_px(traj[0][0], traj[0][1])
        for p in traj[1:]:
            cur = to_px(p[0], p[1])
            hud.draw_line(prev[0], prev[1], cur[0], cur[1], colors["cyan"], thickness=2 if fullscreen else 1)
            prev = cur

    # Start (yellow) & current pose (green)
    sp = to_px(traj[0][0], traj[0][1])
    cp = to_px(traj[-1][0], traj[-1][1])
    hud.draw_circle(sp[0], sp[1], 4 if fullscreen else 3, colors["yellow"], thickness=-1)
    hud.draw_circle(cp[0], cp[1], 5 if fullscreen else 3, colors["green"], thickness=-1)
