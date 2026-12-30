#!/usr/bin/env python3
"""
Interactive Live L1-40 Laser-Camera Extrinsic Calibration Console (PyQt5 + OpenCV).
Connects to PineCam PVIO TCP stream (or replays a .pvio file):
  - Detects 11x8 (30 mm) chessboard in real time via PnP using cam_intrinsics_opencv.json
  - Auto-detects the brightest laser spot inside the chessboard (left-click to override/pin spot)
  - Press SPACE: capture a static sample (averages recent stable L1-40 readings + board PnP + spot pixel)
  - Press BACKSPACE: undo last sample
  - Press ENTER: solve P_c(d) = p0 + d * u_hat, save laser_camera_calib.json, and overlay live dynamic crosshair!
  - Press Q / ESC: exit cleanly
"""

import argparse
from collections import deque
import csv
import json
import math
import os
import socket
import struct
import sys
import threading
import time
from typing import BinaryIO, Optional

import cv2
import numpy as np

# Reuse solver utilities from calibrate_laser.py
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from calibrate_laser import (
    detect_bright_spot_in_quad,
    fit_laser_ray,
    load_intrinsics_json,
    load_intrinsics_kalibr_yaml,
    ray_plane_intersect,
)

PKT_HEADER = struct.Struct("<4sB3xqI")
IMG_HEADER = struct.Struct("<HHIII")
LASER_SAMPLE = struct.Struct("<qiiBBH")

PKT_IMU = 1
PKT_IMG = 2
PKT_META = 3
PKT_LASER = 4
PKT_IMG_JPEG = 5


class LiveState:
    def __init__(self):
        self.lock = threading.Lock()
        self.status = "Connecting..."
        self.eof = False
        self.latest_img: Optional[np.ndarray] = None
        self.img_seq = 0
        self.laser_mm_hist = deque(maxlen=15)
        self.laser_sq_hist = deque(maxlen=15)
        self.laser_ts_hist = deque(maxlen=15)


def read_exact(stream: BinaryIO, n: int) -> bytes:
    chunks = []
    rem = n
    while rem > 0:
        b = stream.read(rem)
        if not b:
            return b""
        chunks.append(b)
        rem -= len(b)
    return b"".join(chunks)


def rx_thread(args, state: LiveState, stop_event: threading.Event):
    fp = None
    sock = None
    try:
        if args.file:
            fp = open(args.file, "rb")
            with state.lock:
                state.status = f"File: {os.path.basename(args.file)}"
        else:
            for i in range(40):
                if stop_event.is_set():
                    return
                try:
                    sock = socket.create_connection((args.host, args.port), timeout=2.0)
                    sock.settimeout(5.0)
                    fp = sock.makefile("rb")
                    with state.lock:
                        state.status = f"Live: {args.host}:{args.port}"
                    break
                except OSError:
                    with state.lock:
                        state.status = f"Waiting {args.host}:{args.port} ({i+1})..."
                    time.sleep(0.25)
            if fp is None:
                with state.lock:
                    state.status = f"Connect failed: {args.host}:{args.port}"
                    state.eof = True
                return

        while not stop_event.is_set():
            hdr = read_exact(fp, PKT_HEADER.size)
            if not hdr:
                with state.lock:
                    state.eof = True
                break
            magic, ptype, ts_ns, plen = PKT_HEADER.unpack(hdr)
            if magic != b"PVIO":
                break
            payload = read_exact(fp, plen)
            if len(payload) != plen:
                break

            decoded = None
            if ptype == PKT_IMG_JPEG:
                decoded = cv2.imdecode(
                    np.frombuffer(payload, dtype=np.uint8, offset=IMG_HEADER.size),
                    cv2.IMREAD_GRAYSCALE,
                )
            elif ptype == PKT_IMG:
                w, h, seq, _, _ = IMG_HEADER.unpack_from(payload, 0)
                arr = np.frombuffer(payload, dtype=np.uint8, offset=IMG_HEADER.size)
                if arr.size == w * h:
                    decoded = arr.reshape((h, w)).copy()

            with state.lock:
                if decoded is not None:
                    _, _, seq, _, _ = IMG_HEADER.unpack_from(payload, 0)
                    state.latest_img = decoded
                    state.img_seq = seq
                elif ptype == PKT_LASER and len(payload) >= LASER_SAMPLE.size:
                    l_ts, dist_mm, _, _, _, sq = LASER_SAMPLE.unpack_from(payload, 0)
                    state.laser_mm_hist.append(dist_mm)
                    state.laser_sq_hist.append(sq)
                    state.laser_ts_hist.append(l_ts)
    finally:
        if fp is not None:
            try:
                fp.close()
            except OSError:
                pass
        if sock is not None:
            try:
                sock.close()
            except OSError:
                pass


def project_laser_crosshair(dist_m: float, calib: dict, K: np.ndarray, dist: np.ndarray) -> Optional[tuple]:
    p0 = np.array(calib["p0_m"], dtype=np.float64)
    u = np.array(calib["u_hat"], dtype=np.float64)
    P_c = p0 + dist_m * u
    if P_c[2] <= 0.05:
        return None
    pts, _ = cv2.projectPoints(P_c.reshape(1, 1, 3), np.zeros((3, 1)), np.zeros((3, 1)), K, dist)
    return float(pts[0, 0, 0]), float(pts[0, 0, 1])


def render_calib_frame(
    frame: Optional[np.ndarray],
    status: str,
    board_ok: bool,
    corners: Optional[np.ndarray],
    board_dist_m: float,
    auto_spot: Optional[tuple],
    manual_spot: Optional[tuple],
    laser_mm: float,
    laser_std: float,
    laser_sq: int,
    samples: list,
    calib: Optional[dict],
    K: np.ndarray,
    dist: np.ndarray,
    banner_msg: str,
) -> np.ndarray:
    W, H = 1080, 580
    canvas = np.full((H, W, 3), (18, 20, 25), dtype=np.uint8)

    # Left: 640x480 camera feed at (14, 48)
    cx0, cy0 = 14, 48
    if frame is not None:
        disp = cv2.resize(frame, (640, 480)) if frame.shape != (480, 640) else frame
        bgr = cv2.cvtColor(disp, cv2.COLOR_GRAY2BGR)
        if board_ok and corners is not None:
            # Draw outer quad of chessboard cleanly
            pts_c = corners.reshape(-1, 2)
            hull = cv2.convexHull(pts_c.astype(np.int32))
            cv2.polylines(bgr, [hull], True, (60, 210, 120), 2, cv2.LINE_AA)
            for p in pts_c[::4]:
                cv2.circle(bgr, (int(p[0]), int(p[1])), 2, (60, 210, 120), -1)

        if auto_spot is not None:
            u, v, pk = auto_spot
            cv2.circle(bgr, (int(round(u)), int(round(v))), 9, (220, 90, 255), 1, cv2.LINE_AA)
            cv2.putText(bgr, f"auto({pk:.0f})", (int(u) + 10, int(v) - 6),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.38, (220, 90, 255), 1, cv2.LINE_AA)

        if manual_spot is not None:
            u, v = manual_spot
            cv2.drawMarker(bgr, (int(round(u)), int(round(v))), (0, 230, 255), cv2.MARKER_CROSS, 18, 2, cv2.LINE_AA)
            cv2.putText(bgr, "PINNED", (int(u) + 10, int(v) + 14),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 230, 255), 1, cv2.LINE_AA)

        # If calibrated, draw predicted green dynamic crosshair for live verification!
        if calib is not None and laser_mm > 20:
            uv = project_laser_crosshair(laser_mm / 1000.0, calib, K, dist)
            if uv is not None:
                pu, pv = int(round(uv[0])), int(round(uv[1]))
                if 0 <= pu < 640 and 0 <= pv < 480:
                    cv2.circle(bgr, (pu, pv), 12, (60, 255, 110), 2, cv2.LINE_AA)
                    cv2.line(bgr, (pu - 18, pv), (pu + 18, pv), (60, 255, 110), 1, cv2.LINE_AA)
                    cv2.line(bgr, (pu, pv - 18), (pu, pv + 18), (60, 255, 110), 1, cv2.LINE_AA)

        canvas[cy0 : cy0 + 480, cx0 : cx0 + 640] = bgr
    else:
        cv2.rectangle(canvas, (cx0, cy0), (cx0 + 640, cy0 + 480), (28, 30, 38), -1)
        cv2.putText(canvas, status, (cx0 + 180, cy0 + 240), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (170, 180, 195), 2, cv2.LINE_AA)
    cv2.rectangle(canvas, (cx0, cy0), (cx0 + 640, cy0 + 480), (75, 80, 95), 1)

    cv2.putText(canvas, f"L1-40 Laser-Camera Calibration  |  {status}", (14, 30),
                cv2.FONT_HERSHEY_SIMPLEX, 0.62, (235, 240, 248), 2, cv2.LINE_AA)

    # Bottom bar
    cv2.putText(
        canvas,
        "Click image: pin spot | Right-click: clear pin | [SPACE] Capture | [BKSP] Undo | [ENTER] Solve | [Q] Quit",
        (14, 558), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (140, 210, 255), 1, cv2.LINE_AA,
    )

    # Right side status & sample table (x = 668..1066)
    rx0, rw = 668, 398
    cv2.rectangle(canvas, (rx0, 48), (rx0 + rw, 528), (26, 28, 35), -1)
    cv2.rectangle(canvas, (rx0, 48), (rx0 + rw, 528), (65, 70, 82), 1)

    y = 74
    b_col = (70, 240, 130) if board_ok else (110, 110, 240)
    dz_txt = f" dZ={board_dist_m*1000 - laser_mm:+.0f}mm" if (board_ok and laser_mm > 20) else ""
    cv2.putText(canvas, f"Board 11x8 : {'LOCKED' if board_ok else 'NOT FOUND'} (Z={board_dist_m:.3f}m{dz_txt})",
                (rx0 + 12, y), cv2.FONT_HERSHEY_SIMPLEX, 0.45, b_col, 1, cv2.LINE_AA)
    y += 28
    l_col = (70, 245, 160) if (laser_mm > 20 and laser_std < 5.0) else (90, 200, 255)
    cv2.putText(canvas, f"L1-40 Laser: {laser_mm/1000.0:.3f}m ({laser_mm:.0f}mm) +/-{laser_std:.1f}mm SQ:{laser_sq}",
                (rx0 + 12, y), cv2.FONT_HERSHEY_SIMPLEX, 0.46, l_col, 1, cv2.LINE_AA)
    y += 28
    cv2.putText(canvas, "Tip: aim red dot onto a BLACK square on the board",
                (rx0 + 12, y), cv2.FONT_HERSHEY_SIMPLEX, 0.41, (180, 190, 205), 1, cv2.LINE_AA)
    y += 22
    cv2.putText(canvas, "Capture 6-8 distances spanning 0.4m .. 3.0m",
                (rx0 + 12, y), cv2.FONT_HERSHEY_SIMPLEX, 0.41, (180, 190, 205), 1, cv2.LINE_AA)

    y += 24
    cv2.line(canvas, (rx0 + 10, y), (rx0 + rw - 10, y), (60, 64, 76), 1)
    y += 22
    cv2.putText(canvas, f"Captured Samples ({len(samples)}):", (rx0 + 12, y),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 210, 120), 1, cv2.LINE_AA)
    y += 22
    for idx, s in enumerate(samples[-9:]):
        real_idx = len(samples) - min(len(samples), 9) + idx + 1
        res_str = ""
        if calib is not None and real_idx - 1 < len(calib.get("residuals_mm", [])):
            res_str = f" err={calib['residuals_mm'][real_idx - 1]:.1f}mm"
        txt = f"#{real_idx:2d} d={s['distance_mm']:4.0f}mm uv=({s['spot_u']:5.1f},{s['spot_v']:5.1f}){res_str}"
        cv2.putText(canvas, txt, (rx0 + 12, y), cv2.FONT_HERSHEY_SIMPLEX, 0.41, (215, 222, 232), 1, cv2.LINE_AA)
        y += 20

    if calib is not None:
        cy_res = 425
        cv2.line(canvas, (rx0 + 10, cy_res - 16), (rx0 + rw - 10, cy_res - 16), (60, 95, 70), 1)
        p0_mm = [round(v * 1000.0, 1) for v in calib["p0_m"]]
        u_hat = [round(v, 5) for v in calib["u_hat"]]
        cv2.putText(canvas, f"SOLVED! RMS={calib['rms_3d_mm']:.2f}mm (max {calib['max_3d_mm']:.2f}mm)",
                    (rx0 + 12, cy_res), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (80, 255, 140), 1, cv2.LINE_AA)
        cv2.putText(canvas, f"p0 [mm] = {p0_mm}",
                    (rx0 + 12, cy_res + 22), cv2.FONT_HERSHEY_SIMPLEX, 0.43, (210, 235, 215), 1, cv2.LINE_AA)
        cv2.putText(canvas, f"u_hat   = {u_hat}",
                    (rx0 + 12, cy_res + 42), cv2.FONT_HERSHEY_SIMPLEX, 0.41, (210, 235, 215), 1, cv2.LINE_AA)
        cv2.putText(canvas, "Green crosshair = live calibrated prediction",
                    (rx0 + 12, cy_res + 64), cv2.FONT_HERSHEY_SIMPLEX, 0.41, (80, 255, 140), 1, cv2.LINE_AA)

    if banner_msg:
        cv2.putText(canvas, banner_msg, (rx0 + 12, 518), cv2.FONT_HERSHEY_SIMPLEX, 0.43, (80, 235, 255), 1, cv2.LINE_AA)

    return canvas


def main() -> int:
    ap = argparse.ArgumentParser(description="Interactive L1-40 Laser-Camera Calibration GUI")
    ap.add_argument("--host", required=True)
    ap.add_argument("--port", type=int, default=9000)
    ap.add_argument("--file", default="", help="Optional offline .pvio file for testing")
    ap.add_argument("--intrinsics", default=os.path.join(os.path.dirname(__file__), "results", "cam_intrinsics_opencv.json"))
    ap.add_argument("--cols", type=int, default=11)
    ap.add_argument("--rows", type=int, default=8)
    ap.add_argument("--square-mm", type=float, default=30.0)
    ap.add_argument("--out-dir", default=os.path.join(os.path.dirname(__file__), "results"))
    ap.add_argument("--append", action="store_true", help="Load existing laser_samples.csv and append new shots")
    ap.add_argument("--headless-snap", default="", help="Render 1 verification frame from --file and exit")
    args = ap.parse_args()

    os.makedirs(args.out_dir, exist_ok=True)
    snap_dir = os.path.join(args.out_dir, "laser_calib_shots")
    os.makedirs(snap_dir, exist_ok=True)

    K, dist = (
        load_intrinsics_kalibr_yaml(args.intrinsics)
        if args.intrinsics.endswith((".yaml", ".yml"))
        else load_intrinsics_json(args.intrinsics)
    )

    sq_m = args.square_mm / 1000.0
    objp = np.zeros((args.rows * args.cols, 3), np.float64)
    objp[:, :2] = np.mgrid[0 : args.cols, 0 : args.rows].T.reshape(-1, 2) * sq_m
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 1e-4)

    state = LiveState()
    stop_event = threading.Event()
    t = threading.Thread(target=rx_thread, args=(args, state, stop_event), daemon=True)
    t.start()

    if args.headless_snap:
        t0 = time.monotonic()
        while time.monotonic() - t0 < 4.0:
            with state.lock:
                if state.latest_img is not None and len(state.laser_mm_hist) >= 3:
                    break
            time.sleep(0.05)
        with state.lock:
            frame = None if state.latest_img is None else state.latest_img.copy()
            las = list(state.laser_mm_hist)
            sqs = list(state.laser_sq_hist)
            st = state.status
        board_ok, corners, board_z, auto_spot = False, None, 0.0, None
        if frame is not None:
            ok, c = cv2.findChessboardCorners(frame, (args.cols, args.rows), cv2.CALIB_CB_FAST_CHECK)
            if ok:
                board_ok = True
                corners = cv2.cornerSubPix(frame, c, (11, 11), (-1, -1), criteria)
                ok_p, rvec, tvec = cv2.solvePnP(objp, corners.astype(np.float64), K, dist)
                if ok_p:
                    board_z = float(tvec[2, 0])
                auto_spot = detect_bright_spot_in_quad(frame, corners.reshape(-1, 2))
        l_mm = float(np.median(las[-5:])) if las else 0.0
        l_std = float(np.std(las[-5:])) if len(las) >= 2 else 0.0
        l_sq = int(sqs[-1]) if sqs else 0
        canvas = render_calib_frame(
            frame, st, board_ok, corners, board_z, auto_spot, None, l_mm, l_std, l_sq,
            [], None, K, dist, "Headless GUI check"
        )
        cv2.imwrite(args.headless_snap, canvas)
        stop_event.set()
        t.join(timeout=2.0)
        print(f"[laser-gui] Saved headless snap -> {args.headless_snap} (board_ok={board_ok}, board_z={board_z:.3f}m, laser={l_mm:.0f}mm)")
        return 0

    from PyQt5 import QtCore, QtGui, QtWidgets

    app = QtWidgets.QApplication(sys.argv)

    class CalibWindow(QtWidgets.QWidget):
        def __init__(self):
            super().__init__()
            self.setWindowTitle("PineCam L1-40 Laser-Camera Calibration")
            self.resize(1080, 580)
            self.setStyleSheet("background-color: #121419;")
            self.samples = []
            self.calib = None
            if args.append:
                existing_csv = os.path.join(args.out_dir, "laser_samples.csv")
                if os.path.exists(existing_csv):
                    with open(existing_csv, "r", encoding="utf-8") as f:
                        for row in csv.DictReader(f):
                            img_p = os.path.join(args.out_dir, row["image_path"])
                            g = cv2.imread(img_p, cv2.IMREAD_GRAYSCALE)
                            if g is None:
                                continue
                            ok_sb, c2 = cv2.findChessboardCornersSB(g, (args.cols, args.rows), cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY)
                            if not ok_sb:
                                continue
                            ok_p, rv, tv = cv2.solvePnP(objp, c2.astype(np.float64), K, dist, flags=cv2.SOLVEPNP_IPPE)
                            if not ok_p:
                                continue
                            u, v = float(row["spot_u"]), float(row["spot_v"])
                            P_c = ray_plane_intersect(u, v, K, dist, rv, tv)
                            self.samples.append({
                                "image_path": row["image_path"],
                                "distance_mm": float(row["distance_mm"]),
                                "spot_u": u,
                                "spot_v": v,
                                "P_c": P_c,
                                "sq": int(float(row.get("sq", 0))),
                            })
                    if len(self.samples) >= 3:
                        self.solve_and_save(quiet=True)
                    print(f"[laser-gui] Loaded {len(self.samples)} existing samples from {existing_csv}", flush=True)
            self.manual_spot: Optional[tuple] = None
            self.banner_msg = ""
            self.banner_until = 0.0

            # Latest detection cache
            self.cur_frame: Optional[np.ndarray] = None
            self.cur_board_ok = False
            self.cur_corners: Optional[np.ndarray] = None
            self.cur_rvec: Optional[np.ndarray] = None
            self.cur_tvec: Optional[np.ndarray] = None
            self.cur_board_z = 0.0
            self.cur_auto_spot: Optional[tuple] = None
            self.cur_laser_mm = 0.0
            self.cur_laser_std = 0.0
            self.cur_laser_sq = 0
            self.last_seq = -1

            layout = QtWidgets.QVBoxLayout(self)
            layout.setContentsMargins(0, 0, 0, 0)
            self.label = QtWidgets.QLabel()
            self.label.setAlignment(QtCore.Qt.AlignCenter)
            self.label.setSizePolicy(QtWidgets.QSizePolicy.Ignored, QtWidgets.QSizePolicy.Ignored)
            self.label.mousePressEvent = self.on_mouse_press
            layout.addWidget(self.label)

            self.timer = QtCore.QTimer(self)
            self.timer.timeout.connect(self.on_tick)
            self.timer.start(40)  # 25 Hz UI refresh

        def set_banner(self, text: str, sec: float = 3.5):
            self.banner_msg = text
            self.banner_until = time.monotonic() + sec
            print(f"[laser-gui] {text}", flush=True)

        def on_mouse_press(self, event: QtGui.QMouseEvent):
            # Map widget click back to 1080x580 canvas -> 640x480 camera area at (14, 48)
            pix = self.label.pixmap()
            if pix is None:
                return
            lw, lh = self.label.width(), self.label.height()
            pw, ph = pix.width(), pix.height()
            ox = (lw - pw) / 2.0
            oy = (lh - ph) / 2.0
            cx = (event.x() - ox) * (1080.0 / max(pw, 1))
            cy = (event.y() - oy) * (580.0 / max(ph, 1))
            if 14 <= cx < 654 and 48 <= cy < 528:
                if event.button() == QtCore.Qt.RightButton:
                    self.manual_spot = None
                    self.set_banner("Cleared manual spot pin (using auto-detect)")
                elif event.button() == QtCore.Qt.LeftButton:
                    self.manual_spot = (cx - 14.0, cy - 48.0)
                    self.set_banner(f"Pinned laser spot at ({self.manual_spot[0]:.1f}, {self.manual_spot[1]:.1f})")

        def on_tick(self):
            with state.lock:
                frame = None if state.latest_img is None else state.latest_img.copy()
                seq = state.img_seq
                status = state.status
                las = list(state.laser_mm_hist)
                sqs = list(state.laser_sq_hist)

            if las:
                recent = las[-5:]
                self.cur_laser_mm = float(np.median(recent))
                self.cur_laser_std = float(np.std(recent)) if len(recent) >= 2 else 0.0
                self.cur_laser_sq = int(sqs[-1]) if sqs else 0

            if frame is not None and seq != self.last_seq:
                self.last_seq = seq
                self.cur_frame = frame
                ok, c2 = cv2.findChessboardCornersSB(
                    frame, (args.cols, args.rows),
                    cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY,
                )
                if ok:
                    ok_p, rvec, tvec = cv2.solvePnP(objp, c2.astype(np.float64), K, dist, flags=cv2.SOLVEPNP_IPPE)
                    if ok_p:
                        self.cur_board_ok = True
                        self.cur_corners = c2
                        self.cur_rvec = rvec
                        self.cur_tvec = tvec
                        self.cur_board_z = float(tvec[2, 0])
                        self.cur_auto_spot = detect_bright_spot_in_quad(frame, c2.reshape(-1, 2))
                    else:
                        self.cur_board_ok = False
                else:
                    self.cur_board_ok = False
                    self.cur_corners = None
                    self.cur_auto_spot = None

            msg = self.banner_msg if time.monotonic() < self.banner_until else ""
            canvas = render_calib_frame(
                self.cur_frame, status, self.cur_board_ok, self.cur_corners, self.cur_board_z,
                self.cur_auto_spot, self.manual_spot, self.cur_laser_mm, self.cur_laser_std, self.cur_laser_sq,
                self.samples, self.calib, K, dist, msg,
            )
            rgb = cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB)
            h, w, ch = rgb.shape
            qimg = QtGui.QImage(rgb.data, w, h, ch * w, QtGui.QImage.Format_RGB888)
            pix = QtGui.QPixmap.fromImage(qimg).scaled(
                self.label.size(), QtCore.Qt.KeepAspectRatio, QtCore.Qt.FastTransformation
            )
            self.label.setPixmap(pix)

        def capture_sample(self):
            if not self.cur_board_ok or self.cur_rvec is None or self.cur_frame is None:
                self.set_banner("Cannot capture: 11x8 board not locked!")
                return
            if self.cur_laser_mm <= 20:
                self.set_banner("Cannot capture: no valid L1-40 reading!")
                return
            if self.cur_laser_std > 3.5:
                self.set_banner(f"Hold still 1s! Laser fluctuating (+/-{self.cur_laser_std:.1f}mm)")
                return
            if self.manual_spot is not None:
                u, v = self.manual_spot
            elif self.cur_auto_spot is not None:
                u, v, _ = self.cur_auto_spot
            else:
                self.set_banner("Cannot capture: click on the laser spot first!")
                return

            P_c = ray_plane_intersect(u, v, K, dist, self.cur_rvec, self.cur_tvec)
            idx = len(self.samples) + 1
            img_name = f"shot_{idx:02d}_{int(round(self.cur_laser_mm))}mm.png"
            cv2.imwrite(os.path.join(snap_dir, img_name), self.cur_frame)
            self.samples.append({
                "image_path": os.path.join("laser_calib_shots", img_name),
                "distance_mm": self.cur_laser_mm,
                "spot_u": u,
                "spot_v": v,
                "P_c": P_c,
                "sq": self.cur_laser_sq,
            })
            self.manual_spot = None
            self.set_banner(f"Captured #{idx}: d={self.cur_laser_mm:.0f}mm, uv=({u:.1f},{v:.1f}), Pz={P_c[2]:.3f}m")
            if len(self.samples) >= 3:
                self.solve_and_save(quiet=True)

        def solve_and_save(self, quiet: bool = False):
            if len(self.samples) < 3:
                self.set_banner("Need at least 3 samples at different distances!")
                return
            ds = np.array([s["distance_mm"] / 1000.0 for s in self.samples], dtype=np.float64)
            pts = np.array([s["P_c"] for s in self.samples], dtype=np.float64)
            uvs = np.array([[s["spot_u"], s["spot_v"]] for s in self.samples], dtype=np.float64)
            res = fit_laser_ray(ds, pts, uvs=uvs, K=K, dist=dist)
            res["num_samples"] = len(self.samples)
            self.calib = res

            # Save JSON + samples CSV for full reproducibility
            out_json = os.path.join(args.out_dir, "laser_camera_calib.json")
            with open(out_json, "w", encoding="utf-8") as f:
                json.dump(res, f, indent=2)
            out_csv = os.path.join(args.out_dir, "laser_samples.csv")
            with open(out_csv, "w", newline="", encoding="utf-8") as f:
                w = csv.writer(f)
                w.writerow(["image_path", "distance_mm", "spot_u", "spot_v", "sq"])
                for s in self.samples:
                    w.writerow([s["image_path"], f"{s['distance_mm']:.1f}", f"{s['spot_u']:.2f}", f"{s['spot_v']:.2f}", s["sq"]])
            if not quiet:
                self.set_banner(f"SAVED laser_camera_calib.json! RMS={res['rms_3d_mm']:.2f}mm (n={len(self.samples)})", 5.0)

        def keyPressEvent(self, event: QtGui.QKeyEvent):
            k = event.key()
            if k in (QtCore.Qt.Key_Q, QtCore.Qt.Key_Escape):
                self.close()
            elif k in (QtCore.Qt.Key_Space, QtCore.Qt.Key_C):
                self.capture_sample()
            elif k in (QtCore.Qt.Key_Return, QtCore.Qt.Key_Enter, QtCore.Qt.Key_K):
                self.solve_and_save(quiet=False)
            elif k == QtCore.Qt.Key_Backspace:
                if self.samples:
                    self.samples.pop()
                    if len(self.samples) >= 3:
                        self.solve_and_save(quiet=True)
                    else:
                        self.calib = None
                    self.set_banner(f"Undid last sample (remaining: {len(self.samples)})")
            else:
                super().keyPressEvent(event)

    win = CalibWindow()
    win.showNormal()
    win.raise_()
    win.activateWindow()
    try:
        app.exec_()
    finally:
        stop_event.set()
        t.join(timeout=2.0)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
