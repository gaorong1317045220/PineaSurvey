#!/usr/bin/env python3
"""
PineCam (MaixCAM2 / AX630C) Native Touchscreen VIO + L1-40 Room Scanner App
- Standalone handheld capture: NO PC needed while walking around the room!
- P6.9 native acquisition. RGB JPEG, IMU, L1 and on-board VIO.
- Motion-aware scan cues. Optional bounded MiniCPM-V review, touch-to-talk offline commands.
- Records directly to PineCam eMMC (/root/vio_capture/data/rec_YYYYMMDD_HHMMSS/)
  in exact PC-compatible format (session.pvio + cam0.csv + imu0.csv + laser0.csv + vio_board_traj.txt)
"""

from functools import lru_cache
import collections
import glob
import json
import math
import os
import queue
import signal
import struct
import subprocess
import sys
import threading
import time
import traceback

sys.path.insert(0, "/root/vio_capture")

from maix import app, camera, display, image, touchscreen
from l1_laser import LASER_SAMPLE_STRUCT
sys.path.insert(0, "/root/vio_capture/pinea_survey")
if os.path.isfile(os.path.join(os.path.dirname(os.path.realpath(__file__)),'r2io.py')):
    sys.path.insert(0,os.path.dirname(os.path.realpath(__file__)))
import panel69, r2io, survey_ui as ui
import field67 as field
import hud67, outline68, speech68, assistant68
from p63_guide import Guide, status
from p63_device import GuardedLaser
from p63_map import key_ready
from pump63 import FramePump,review_draw
try:
    from vio66 import LiveLocalVIO, draw_live_minimap
except Exception:
    LiveLocalVIO = None
    draw_live_minimap = None

PKT_HEADER = struct.Struct("<4sB3xqI")
IMG_HEADER = struct.Struct("<HHIII")
IMU_SAMPLE = struct.Struct("<qI6f")
IMU_SAMPLE_SIZE = 36
PKT_IMU = 1
PKT_IMG = 2
PKT_META = 3
PKT_LASER = 4
PKT_IMG_JPEG = 5

VIO_ROOT = "/root/vio_capture"
IMU_BIN = os.path.join(VIO_ROOT, "imu_fifo_reader")
CALIB_JSON = os.path.join(VIO_ROOT, "board_calib.json")
DATA_ROOT = os.path.join(VIO_ROOT, "data")
BUSY_PATH = "/maixapp/modelbest/run/busy"
ZH_FONT_PATH = "/maixapp/share/font/SourceHanSansCN-Regular.otf"


def pack_packet(pkt_type: int, ts_ns: int, payload: bytes) -> bytes:
    return PKT_HEADER.pack(b"PVIO", pkt_type, ts_ns, len(payload)) + payload


def read_battery_pct() -> int:
    for p in glob.glob("/sys/class/power_supply/*/capacity"):
        try:
            with open(p, "r") as f:
                return int(f.read().strip())
        except Exception:
            pass
    return -1


def load_board_calib():
    """Load camera K, dist, laser (p0_m, u_hat), and R_ic/p_ic for live crosshair, tilt & local VIO."""
    default = {
        "fx": 518.69, "fy": 512.63, "cx": 323.91, "cy": 248.94,
        "p0_m": [-0.0125, -0.0226, 0.0497],
        "u_hat": [0.0434, -0.0535, 0.9976],
        "u_imu": [0.0434, 0.0535, -0.9976],
        "R_ic": ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)),
        "p_ic": (0.0, 0.0, 0.0),
    }
    if not os.path.exists(CALIB_JSON):
        return default
    try:
        with open(CALIB_JSON, "r", encoding="utf-8") as f:
            d = json.load(f)
        K = d["K"]
        u = d["u_hat"]
        un = math.sqrt(u[0] * u[0] + u[1] * u[1] + u[2] * u[2]) or 1.0
        u = [u[0] / un, u[1] / un, u[2] / un]
        R_ic = d["R_ic"]
        # Use the same camera centre as the installed native IMU-camera profile.
        p_ic = d.get("p_ic") or d.get("t_ic") or [0.000555, 0.000381, -0.019989]
        u_imu = [
            R_ic[0][0] * u[0] + R_ic[0][1] * u[1] + R_ic[0][2] * u[2],
            R_ic[1][0] * u[0] + R_ic[1][1] * u[1] + R_ic[1][2] * u[2],
            R_ic[2][0] * u[0] + R_ic[2][1] * u[1] + R_ic[2][2] * u[2],
        ]
        return {
            "fx": float(K[0][0]), "fy": float(K[1][1]),
            "cx": float(K[0][2]), "cy": float(K[1][2]),
            "p0_m": [float(x) for x in d["p0_m"]],
            "u_hat": u,
            "u_imu": u_imu,
            "R_ic": tuple(tuple(float(v) for v in row) for row in R_ic),
            "p_ic": tuple(float(v) for v in p_ic),
        }
    except Exception:
        return default


class FastMahony:
    """Zero-numpy ultra-light 6-axis Mahony AHRS with instant gravity alignment on first sample."""

    def __init__(self, kp: float = 1.8, ki: float = 0.02):
        self.kp = kp
        self.ki = ki
        self.qw, self.qx, self.qy, self.qz = 1.0, 0.0, 0.0, 0.0
        self.ix, self.iy, self.iz = 0.0, 0.0, 0.0
        self.last_ts = 0
        self.inited = False

    def _init_from_acc(self, ax: float, ay: float, az: float):
        an = math.sqrt(ax * ax + ay * ay + az * az)
        if not (2.0 < an < 25.0):
            return
        ax /= an
        ay /= an
        az /= an
        if az < -0.9999:
            self.qw, self.qx, self.qy, self.qz = 0.0, 1.0, 0.0, 0.0
        else:
            w = 1.0 + az
            x, y, z = ay, -ax, 0.0
            inv = 1.0 / (math.sqrt(w * w + x * x + y * y) or 1.0)
            self.qw, self.qx, self.qy, self.qz = w * inv, x * inv, y * inv, 0.0
        self.inited = True

    def update(self, ts_ns: int, ax: float, ay: float, az: float, gx: float, gy: float, gz: float):
        if not self.inited:
            self._init_from_acc(ax, ay, az)
            self.last_ts = ts_ns
            return
        dt = (ts_ns - self.last_ts) * 1e-9
        self.last_ts = ts_ns
        if dt <= 0.0 or dt > 0.2:
            return
        w, x, y, z = self.qw, self.qx, self.qy, self.qz
        an = math.sqrt(ax * ax + ay * ay + az * az)
        if 1.0 < an < 30.0:
            ax /= an
            ay /= an
            az /= an
            vx = 2.0 * (x * z - w * y)
            vy = 2.0 * (w * x + y * z)
            vz = w * w - x * x - y * y + z * z
            ex = ay * vz - az * vy
            ey = az * vx - ax * vz
            ez = ax * vy - ay * vx
            self.ix += ex * dt
            self.iy += ey * dt
            self.iz += ez * dt
            gx += self.kp * ex + self.ki * self.ix
            gy += self.kp * ey + self.ki * self.iy
            gz += self.kp * ez + self.ki * self.iz
        hdt = 0.5 * dt
        nw = w + (-x * gx - y * gy - z * gz) * hdt
        nx = x + (w * gx + y * gz - z * gy) * hdt
        ny = y + (w * gy - x * gz + z * gx) * hdt
        nz = z + (w * gz + x * gy - y * gx) * hdt
        inv = 1.0 / (math.sqrt(nw * nw + nx * nx + ny * ny + nz * nz) or 1.0)
        self.qw, self.qx, self.qy, self.qz = nw * inv, nx * inv, ny * inv, nz * inv

    def beam_pitch_deg(self, u_imu) -> float:
        w, x, y, z = self.qw, self.qx, self.qy, self.qz
        r20 = 2.0 * (x * z - y * w)
        r21 = 2.0 * (y * z + x * w)
        r22 = 1.0 - 2.0 * (x * x + y * y)
        sin_p = r20 * u_imu[0] + r21 * u_imu[1] + r22 * u_imu[2]
        if sin_p > 1.0:
            sin_p = 1.0
        elif sin_p < -1.0:
            sin_p = -1.0
        return math.degrees(math.asin(sin_p))


class LocalSessionRecorder:
    """Async writer saving exact PC-compatible session.pvio + imu0.csv + laser0.csv + cam0.csv + openings_manual.jsonl."""

    def __init__(self, base_dir: str, meta: dict):
        os.makedirs(base_dir, exist_ok=True)
        stamp = time.strftime("%Y%m%d_%H%M%S")
        self.session_name = f"rec_{stamp}"
        self.session_dir = os.path.join(base_dir, self.session_name)
        if os.path.exists(self.session_dir):
            self.session_name += "_" + str(time.monotonic_ns())
            self.session_dir = os.path.join(base_dir,self.session_name)
        os.makedirs(self.session_dir, exist_ok=False)

        self.pvio_fp = open(os.path.join(self.session_dir, "session.pvio"), "wb", buffering=512 * 1024)
        self.imu_fp = open(os.path.join(self.session_dir, "imu0.csv"), "w", buffering=64 * 1024)
        self.cam_fp = open(os.path.join(self.session_dir, "cam0.csv"), "w", buffering=32 * 1024)
        self.las_fp = open(os.path.join(self.session_dir, "laser0.csv"), "w", buffering=32 * 1024)
        self.openings_fp = open(os.path.join(self.session_dir, "openings_manual.jsonl"), "w", encoding="utf-8", buffering=4096)

        self.imu_fp.write("#timestamp_ns,hw_ts_25us,w_x_rad_s,w_y_rad_s,w_z_rad_s,a_x_m_s2,a_y_m_s2,a_z_m_s2\n")
        self.cam_fp.write("#timestamp_ns,seq,width,height,exposure_us,gain,luma_mean\n")
        self.las_fp.write("#timestamp_ns,seq,distance_mm,source,flags,quality\n")

        meta_pkt = pack_packet(PKT_META, meta["start_monotonic_ns"], json.dumps(meta).encode("utf-8"))
        self.pvio_fp.write(meta_pkt)

        self.start_wall = time.monotonic()
        self.img_count = 0
        self.camera_timing=dict(prev=0,first=0,max_ns=0,over50=0,backward=0,queue_max=0)
        self.imu_count = 0
        self.laser_count = 0
        self.wall_sweep_count = 0
        self.wall_shot_count = 0
        self.dropped_imgs = 0
        self.dropped_imu=self.dropped_laser=self.dropped_events=0
        self.failure=""
        self._q: "queue.Queue[tuple | None]" = queue.Queue(maxsize=512)
        self._closed = False
        self._thread = threading.Thread(target=self._writer, daemon=True)
        self._thread.start()
        # Reduce full-heap collection pauses on the two-core board. Keep
        # cyclic garbage collection active, restore the process policy on stop.
        import gc
        self._gc_thresholds=gc.get_threshold()
        small,medium,large=self._gc_thresholds
        if small:
            gc.set_threshold(max(3500,small),max(16,medium),max(20,large))

    def push_imu(self, first_ts: int, payload: bytes, n_samples: int):
        if self._closed:
            return
        try:
            self._q.put_nowait(("imu", first_ts, payload, n_samples))
        except queue.Full:
            self.dropped_imu+=n_samples

    def push_laser(self, ts_ns: int, dist_mm: int, seq: int, src: int, quality: int, flags: int = 0):
        if self._closed:
            return
        try:
            self._q.put_nowait(("las", ts_ns, dist_mm, seq, src, quality, flags))
        except queue.Full:
            self.dropped_laser+=1

    def push_img(self, ts_ns: int, seq: int, w: int, h: int, exp_us: int, gain: int, jpg_bytes: bytes):
        if self._closed:
            return
        try:
            self._q.put_nowait(("img", ts_ns, seq, w, h, exp_us, gain, jpg_bytes))
        except queue.Full:
            self.dropped_imgs += 1

    def push_opening_event(self, record: dict):
        if self._closed:
            return
        try:
            self._q.put_nowait(("opening", json.dumps(record, ensure_ascii=False) + "\n"))
        except queue.Full:
            self.dropped_events+=1

    def _writer(self):
        try:
            self._drain()
        except Exception as e:
            self.failure=type(e).__name__

    def _drain(self):
        while True:
            item = self._q.get()
            if item is None:
                break
            kind = item[0]
            if kind == "imu":
                _, first_ts, payload, n_samples = item
                self.pvio_fp.write(pack_packet(PKT_IMU, first_ts, payload))
                lines = []
                for i in range(n_samples):
                    s_ts, hw_ts, ax, ay, az, gx, gy, gz = IMU_SAMPLE.unpack_from(payload, i * IMU_SAMPLE_SIZE)
                    lines.append(f"{s_ts},{hw_ts},{gx:.6f},{gy:.6f},{gz:.6f},{ax:.6f},{ay:.6f},{az:.6f}\n")
                self.imu_fp.write(''.join(lines))
                self.imu_count += n_samples
            elif kind == "las":
                _, ts_ns, dist_mm, seq, src, quality, flags = item
                payload = LASER_SAMPLE_STRUCT.pack(ts_ns, dist_mm, seq, src, flags, quality)
                self.pvio_fp.write(pack_packet(PKT_LASER, ts_ns, payload))
                self.las_fp.write(f"{ts_ns},{seq},{dist_mm},{src},{flags},{quality}\n")
                self.laser_count += 1
                if flags == 1:
                    self.wall_sweep_count += 1
                elif flags == 2:
                    self.wall_shot_count += 1
            elif kind == "img":
                _, ts_ns, seq, w, h, exp_us, gain, jpg_bytes = item
                q=self.camera_timing
                q['queue_max']=max(q['queue_max'],self._q.qsize())
                if q['prev']:
                    dt=ts_ns-q['prev']
                    q['max_ns']=max(q['max_ns'],dt)
                    q['over50']+=int(dt>50000000)
                    q['backward']+=int(dt<=0)
                else:q['first']=ts_ns
                q['prev']=ts_ns
                hdr = IMG_HEADER.pack(w, h, seq, exp_us, gain)
                self.pvio_fp.write(PKT_HEADER.pack(b"PVIO",PKT_IMG_JPEG,ts_ns,len(hdr)+len(jpg_bytes))+hdr)
                self.pvio_fp.write(jpg_bytes)
                self.cam_fp.write(f"{ts_ns},{seq},{w},{h},{exp_us},{gain},0.0\n")
                self.img_count += 1
            elif kind == "opening":
                _, line = item
                self.openings_fp.write(line)
                self.openings_fp.flush()

    def close(self) -> tuple:
        if self._closed:
            return self.session_name, self.img_count, self.imu_count, self.laser_count, self.wall_sweep_count, self.wall_shot_count
        self._closed = True
        import gc
        gc.set_threshold(*self._gc_thresholds)
        try:
            self._q.put(None,timeout=1)
        except queue.Full:
            self.failure="backlog"
        self._thread.join(5)
        if self._thread.is_alive():
            self.failure="timeout"
        else:
            for fp in (self.pvio_fp,self.imu_fp,self.cam_fp,self.las_fp,self.openings_fp):
                try:
                    fp.close()
                except Exception as e:
                    self.failure=type(e).__name__
        return self.session_name, self.img_count, self.imu_count, self.laser_count, self.wall_sweep_count, self.wall_shot_count


def in_rect(x: int, y: int, r: tuple) -> bool:
    return r[0] <= x <= r[0] + r[2] and r[1] <= y <= r[1] + r[3]


def draw_rounded_rect(hud, x: int, y: int, w: int, h: int, r: int, fill_col=None, border_col=None, border_w: int = 1):
    """Draw a smooth rounded-corner pill/card using fast native MaixPy primitives."""
    r = max(0, min(r, w // 2, h // 2))
    if fill_col is not None:
        if r > 0:
            hud.draw_rect(x + r, y, w - 2 * r, h, fill_col, thickness=-1)
            hud.draw_rect(x, y + r, w, h - 2 * r, fill_col, thickness=-1)
            hud.draw_circle(x + r, y + r, r, fill_col, thickness=-1)
            hud.draw_circle(x + w - r - 1, y + r, r, fill_col, thickness=-1)
            hud.draw_circle(x + r, y + h - r - 1, r, fill_col, thickness=-1)
            hud.draw_circle(x + w - r - 1, y + h - r - 1, r, fill_col, thickness=-1)
        else:
            hud.draw_rect(x, y, w, h, fill_col, thickness=-1)
    if border_col is not None and border_w > 0:
        if r > 0:
            hud.draw_line(x + r, y, x + w - r - 1, y, border_col, thickness=border_w)
            hud.draw_line(x + r, y + h - 1, x + w - r - 1, y + h - 1, border_col, thickness=border_w)
            hud.draw_line(x, y + r, x, y + h - r - 1, border_col, thickness=border_w)
            hud.draw_line(x + w - 1, y + r, x + w - 1, y + h - r - 1, border_col, thickness=border_w)
            # Corner arcs approximated cleanly by corner accent dots/small circles
            hud.draw_circle(x + r, y + r, r, border_col, thickness=border_w)
            hud.draw_circle(x + w - r - 1, y + r, r, border_col, thickness=border_w)
            hud.draw_circle(x + r, y + h - r - 1, r, border_col, thickness=border_w)
            hud.draw_circle(x + w - r - 1, y + h - r - 1, r, border_col, thickness=border_w)
            # Re-fill interior to clip inner halves of corner circles cleanly
            if fill_col is not None and w > 2 * r + 2 and h > 2 * r + 2:
                hud.draw_rect(x + r, y + border_w, w - 2 * r, h - 2 * border_w, fill_col, thickness=-1)
                hud.draw_rect(x + border_w, y + r, w - 2 * border_w, h - 2 * r, fill_col, thickness=-1)
        else:
            hud.draw_rect(x, y, w, h, border_col, thickness=border_w)


@lru_cache(maxsize=128)
def measure_text(text: str, scale: float) -> tuple:
    try:
        sz = image.string_size(text, scale=scale)
        return int(sz.width()), int(sz.height())
    except Exception:
        est_w = int(sum(20 if ord(c) > 127 else 11 for c in text) * scale)
        est_h = int(22 * scale)
        return est_w, est_h


def draw_centered_text(hud, rect: tuple, text: str, col, scale: float = 0.85, dy: int = 0):
    rx, ry, rw, rh = rect
    tw, th = measure_text(text, scale)
    if tw>rw-10:
        scale*=max(.3,(rw-10)/max(tw,1))
        tw,th=measure_text(text,scale)
    tx = rx + max(4, (rw - tw) // 2)
    ty = ry + max(2, (rh - th) // 2) + dy
    hud.draw_string(tx, ty, text, col, scale=scale)


def draw_battery_icon(hud, x: int, y: int, pct: int, c_border, c_fill, c_bg):
    """Draw a crisp 28x14 graphical battery icon."""
    hud.draw_rect(x, y, 26, 14, c_bg, thickness=-1)
    hud.draw_rect(x, y, 26, 14, c_border, thickness=1)
    hud.draw_rect(x + 26, y + 4, 3, 6, c_border, thickness=-1)
    if pct >= 0:
        fw = max(2, int(22 * min(100, pct) / 100.0))
        hud.draw_rect(x + 2, y + 2, fw, 10, c_fill, thickness=-1)


def rotate_vec_by_quat(q_wxyz: tuple, v: list) -> tuple:
    w, x, y, z = q_wxyz
    vx, vy, vz = v
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    rx = vx + w * tx + (y * tz - z * ty)
    ry = vy + w * ty + (z * tx - x * tz)
    rz = vz + w * tz + (x * ty - y * tx)
    return rx, ry, rz


OPENING_KIND_META = {
    "door": ("房门", [("left", "左门框"), ("right", "右门框"), ("top", "门顶")]),
    "window": ("外窗", [("left", "左窗框"), ("right", "右窗框"), ("bottom", "窗台"), ("top", "窗顶")]),
    "glass": ("玻璃隔断", [("left", "左边框"), ("right", "右边框"), ("bottom", "下沿"), ("top", "上沿")]),
}


def run_scanner(duration_s: float = 0.0, laser_mode_init: str = "fast", laser_rate_init: int = 20):
    stop_event = threading.Event()
    sys.setswitchinterval(.0015)
    pump=None
    review_at=None
    page=0
    review_last=-10
    manual_offer=[None]

    def _sig(signum, frame):
        stop_event.set()

    signal.signal(signal.SIGINT, _sig)
    signal.signal(signal.SIGTERM, _sig)

    busy_created = False
    if os.path.isdir(os.path.dirname(BUSY_PATH)):
        try:
            with open(BUSY_PATH, "w") as f:
                f.write(str(os.getpid()))
            busy_created = True
        except Exception:
            pass

    use_zh = False
    if os.path.exists(ZH_FONT_PATH):
        try:
            image.load_font("zh", ZH_FONT_PATH, size=20)
            image.set_default_font("zh")
            use_zh = True
        except Exception:
            use_zh = False

    calib = load_board_calib()
    # A new bracket changes the relative laser ray. Fallback orientation and
    # inclination come from the optical axis. Keep approximate coverage hints separate.
    forward_cam=[row[2] for row in calib['R_ic']]
    ahrs = FastMahony()
    state_lock = threading.Lock()

    laser_mode = laser_mode_init
    laser_rate = laser_rate_init
    latest_laser_mm = -1
    latest_laser_sq = 0
    latest_laser_wall = 0.0
    laser_ts_hist = collections.deque(maxlen=40)
    laser_recent = collections.deque(maxlen=12)
    imu_ts_hist = collections.deque(maxlen=120)
    img_ts_hist = collections.deque(maxlen=60)
    recorder_box = [None]
    live_vio_box = [None]
    minimap_fullscreen = [False]
    sweep_active = [False]
    toast_msg = ""
    toast_until = 0.0

    # AI Copilot & Guided Opening Laser Measurement state
    ai_enabled = key_ready()
    zone_idx = 0
    zone_until=0.
    zone_page=0
    manual_notes=0
    copilot = None
    opening_seq = [0]
    guide_state = {
        "active": False,
        "opening_id": 0,
        "kind": "",
        "cn_name": "",
        "steps": [],
        "captures": [],
        "ai_text": "",
    }

    def on_ai_opening_detected(kind: str, text: str):
        cn_name, steps = OPENING_KIND_META.get(kind, OPENING_KIND_META["window"])
        with state_lock:
            if guide_state["active"]:
                return
            opening_seq[0] += 1
            guide_state["active"] = True
            guide_state["opening_id"] = opening_seq[0]
            guide_state["kind"] = kind
            guide_state["cn_name"] = cn_name
            guide_state["steps"] = list(steps)
            guide_state["captures"] = []
            guide_state["ai_text"] = text[:40]
            rec_now = recorder_box[0]
        if copilot is not None:
            copilot.set_measuring_busy(True)
        if rec_now is not None:
            rec_now.push_opening_event({
                "event": "ai_detected",
                "opening_id": opening_seq[0],
                "kind": kind,
                "ts_ns": time.monotonic_ns(),
                "ai_text": text,
            })

    last_check = ai_confirm = l1_confirm = 0.
    end_at = float("inf")
    test = None
    last_ack = {}
    last_session = ""
    last_report = {}
    save_page=False
    saved_outline={}
    show_saved_map=False
    short_take=False
    timed_take=False
    speech=speech68.Speech()
    hardware=r2io.Board()
    controls=panel69.Controls(os.path.join(VIO_ROOT,'r2_keys69.json'))
    help_until=0.
    key_sweep=False
    last_key_action=''
    last_key_time=0.
    diagnostic=False
    listen_rec=None
    listen_frame=None
    stop_reason=""
    latest_space=-1
    net='IP 未知'
    imu_ok=False
    def toggle_ai_copilot():
        nonlocal ai_enabled,ai_confirm,toast_msg,toast_until
        ai_confirm=0.
        speech.cancel()
        if copilot:copilot.mute68=False
        if ai_enabled:
            ai_enabled=False
            if copilot is not None:copilot.privacy_off()
            toast_msg='已切回本地  ·  画面不再发送'
        elif not key_ready():
            toast_msg='面壁暂不可用  ·  本地引导中'
        else:
            ai_enabled=True
            if copilot is not None:
                copilot.resume_cloud(time.monotonic()-copilot.start)
            toast_msg='面壁巡检已开  ·  长按中键可提问'
        toast_until=time.monotonic()+2.8

    disp = None
    ts = None
    cam = None
    imu_proc = None
    laser_reader = None

    C_BG = image.Color.from_rgb(11, 26, 35)
    C_PANEL = image.Color.from_rgb(28, 49, 61)
    C_CARD = image.Color.from_rgb(35, 58, 68)
    C_BORDER = image.Color.from_rgb(49, 78, 88)
    C_WHITE = image.Color.from_rgb(245, 248, 255)
    C_GRAY = image.Color.from_rgb(170, 193, 200)
    C_GREEN = image.Color.from_rgb(134, 232, 182)
    C_DGREEN = image.Color.from_rgb(16, 74, 48)
    C_BRIGHT_GREEN = image.Color.from_rgb(22, 163, 88)
    C_RED = image.Color.from_rgb(255, 113, 91)
    C_DRED = image.Color.from_rgb(115, 26, 36)
    C_YELLOW = image.Color.from_rgb(255, 182, 81)
    C_AMBER = image.Color.from_rgb(116, 78, 18)
    C_MEAS = image.Color.from_rgb(255, 130, 67)
    C_MEAS_BG = image.Color.from_rgb(132, 54, 18)
    C_CYAN = image.Color.from_rgb(83, 236, 201)
    C_DCYAN = image.Color.from_rgb(16, 62, 86)
    palette=(C_BG,C_BORDER,C_WHITE,C_GRAY,C_CYAN,C_YELLOW,C_GREEN,C_RED,C_PANEL)

    def start_laser(mode: str, rate: int):
        nonlocal laser_reader
        if laser_reader is not None:
            raise RuntimeError("previous L1 session still open")

        def on_laser(ts_ns: int, dist_mm: int, l_seq: int, src: int, quality: int):
            nonlocal latest_laser_mm, latest_laser_sq, latest_laser_wall
            now_w = time.monotonic()
            with state_lock:
                latest_laser_mm = dist_mm
                latest_laser_sq = quality
                latest_laser_wall = now_w
                laser_ts_hist.append(ts_ns)
                laser_recent.append((now_w, ts_ns, dist_mm, l_seq, src, quality))
                rec = recorder_box[0]
                is_sweep = sweep_active[0]
                lvio = live_vio_box[0]
            if rec is not None:
                rec.push_laser(ts_ns, dist_mm, l_seq, src, quality, flags=(1 if is_sweep else 0))
            if lvio is not None:
                lvio.feed_laser(ts_ns, dist_mm, l_seq, src, (1 if is_sweep else 0), quality)
                # Only paint if the measured range and the current camera pose
                # are close in sensor time. This is a display proxy, not hardware sync.
                if abs(ts_ns-104000000-getattr(lvio,'last_frame_ns63',0))<=90000000:
                    lvio.add_laser_hit(dist_mm, ahrs.beam_pitch_deg(calib["u_imu"]), is_sweep)

        lr = r2io.checked_laser(GuardedLaser)(hardware,dev=r2io.PORT, baud=38400, mode=mode, rate_hz=rate, on_sample=on_laser)
        laser_reader = lr
        lr.start_confirmed(end_at)

    def shutdown_laser():
        nonlocal laser_reader, last_ack, latest_laser_wall, latest_laser_mm
        if laser_reader is not None:
            try:
                last_ack=laser_reader.stop()
                if not isinstance(last_ack,dict) or not last_ack:last_ack={'iHALT':False,'iLD:0':False}
            except Exception:
                last_ack={'iHALT':False,'iLD:0':False}
            finally:
                low=hardware.off()
                if isinstance(last_ack,dict):last_ack['L_ON_low']=low and last_ack.get('L_ON_low',False)
            laser_reader = None
        with state_lock:
            latest_laser_wall = 0.
            latest_laser_mm = -1
            laser_recent.clear()
            laser_ts_hist.clear()
    def begin_session(use_laser, limit):
        nonlocal copilot,last_session,end_at,last_ack,last_report,review_at,page,review_last
        nonlocal timed_take,short_take,saved_outline,show_saved_map,manual_notes
        nonlocal help_until,key_sweep
        help_until=0.
        key_sweep=False
        manual_notes=0
        speech.cancel()
        nonlocal toast_msg,toast_until,stop_reason,test,l1_confirm,ai_confirm,latest_space
        latest_space=field.space_mib(DATA_ROOT if os.path.isdir(DATA_ROOT) else VIO_ROOT)
        controls.cancel()
        msg=field.preflight(latest_space,imu_ok,use_laser,last_ack) or (hardware.check() if use_laser else '')
        l1_confirm=ai_confirm=0.
        if msg:
            toast_msg=msg
            toast_until=time.monotonic()+5
            test=None
            return False
        stop_reason=""
        toast_msg=""
        review_at=None
        manual_offer[0]=None
        page=0
        review_last=-10
        if use_laser or not last_ack or field.acknowledged(last_ack):
            last_ack={}
        last_report={}
        layers.clear()
        timing.clear()
        meta = dict(width=cam_w,height=cam_h,cam_div=1,camera_fps=30,imu_odr_hz=208,exposure_us=actual_exp,
            gain_readback=actual_gain,jpeg_quality=80,laser_uart=r2io.PORT,profile="RM01_V3_R2",laser_extrinsics_verified=False,laser_baud=38400,
            laser_mode=laser_mode if use_laser else "off",laser_rate_hz=laser_rate if use_laser else 0,
            start_monotonic_ns=time.monotonic_ns(),acquisition="P6.9",product="Pinea Survey",map_allowed=ai_enabled)
        try:
            new_rec=LocalSessionRecorder(DATA_ROOT, meta)
        except OSError:
            toast_msg="存储写入失败，未启动"
            toast_until=time.monotonic()+5
            test=None
            return False
        timed_take=short_take and test is None
        short_take=False
        if timed_take:limit=70
        saved_outline={}
        show_saved_map=False
        last_session=new_rec.session_name
        end_at=new_rec.start_wall+limit
        if laser_reader is not None:
            laser_reader.deadline=end_at
        with state_lock:
            recorder_box[0]=new_rec
            minimap_fullscreen[0]=False
        new_vio=None
        try:
            if LiveLocalVIO is not None and LiveLocalVIO.is_available():
                new_vio=LiveLocalVIO(calib,session_dir=new_rec.session_dir,cam_stride=2)
                if not new_vio.start():
                    new_vio=None
        except Exception:
            if new_vio:
                try:new_vio.stop()
                except Exception:pass
            new_vio=None
        with state_lock:
            live_vio_box[0]=new_vio
        def propose(kind,text):
            # The new head invalidates the old projected beam position and derived sizes.
            manual_offer[0]=None
        copilot=Guide(new_rec.session_dir,ai_enabled,use_laser,propose,new_rec.start_wall,
                      calib=calib,limit=test['limit'] if test else (8 if timed_take else 48))
        copilot.log(0,'zone_mark',label=ui.room(zone_idx),seq=seq,ts_ns=ts_ns)
        copilot.test_mode=test is not None
        if use_laser:
            try:
                start_laser(laser_mode,laser_rate)
            except Exception:
                stop_reason="检查滑锁和 J103，核对关光"
                finish_session()
                return False
        return True


    def finish_session():
        nonlocal copilot,ai_enabled,last_report,test,toast_msg,toast_until,last_check,ai_confirm,l1_confirm,review_at,save_page
        nonlocal saved_outline,listen_rec,listen_frame
        nonlocal help_until,key_sweep
        controls.cancel()
        help_until=0.
        key_sweep=False
        listen_rec=listen_frame=None
        wanted_laser=bool(copilot and copilot.laser)
        review_at=None
        with state_lock:
            sweep_active[0]=False
            old_rec,old_vio=recorder_box[0],live_vio_box[0]
            recorder_box[0]=live_vio_box[0]=None
            minimap_fullscreen[0]=guide_state["active"]=False
        ai_enabled=bool(ai_enabled and key_ready())
        ai_confirm=l1_confirm=0.
        if copilot is not None:
            copilot.cancel.set()
        shutdown_laser()
        speech.cancel()
        if copilot is not None:
            try:
                copilot.stop()
                saved_outline=copilot.progress68 or {}
                last_report=copilot.report()
                last_report.update(zone=ui.room(zone_idx),manual_notes=manual_notes)
            except Exception as e:
                last_report={"guide_error":type(e).__name__}
            copilot=None
        if old_vio is not None:
            try:
                old_vio.stop()
                last_report['vio64']=dict(old_vio.c)
            except Exception as e:
                last_report["vio_error"]=type(e).__name__
        if old_rec is not None:
            sname,n_i,n_m,n_l,n_sw,n_sh=old_rec.close()
            q=old_rec.camera_timing
            last_report['camera_timing']=dict(q,hz=round((n_i-1)*1e9/(q['prev']-q['first']),4)
                    if n_i>=2 and q['prev']>q['first'] else None)
            last_report.update(hardware='RM01_V3_R2',laser_extrinsics_verified=False,saved=[n_i,n_m,n_l],dropped=old_rec.dropped_imgs,laser_requested=wanted_laser,stop_cause=stop_reason,
                timings_ms={k:round(1000*sum(v)/len(v),2) for k,v in timing.items() if v})
            toast_msg=f"已保存 {sname} · 提示{last_report.get('played',0)}次"
            last_report.update(write_error=old_rec.failure,imu_loss=old_rec.dropped_imu,
                               l1_loss=old_rec.dropped_laser,events_loss=old_rec.dropped_events)
            if not old_rec.failure:
                try:
                    for filename in ('session.pvio','cam0.csv','imu0.csv','laser0.csv'):
                        with open(os.path.join(old_rec.session_dir,filename),'rb') as handle:
                            os.fsync(handle.fileno())
                except OSError:
                    last_report['write_error']='sync'
            try:
                path=os.path.join(old_rec.session_dir,'quality63.json')
                with open(path+'.tmp','w',encoding='utf8') as f:
                    json.dump(dict(status=last_report,laser_stop=last_ack),f,ensure_ascii=False)
                    f.flush()
                    os.fsync(f.fileno())
                os.replace(path+'.tmp',path)
            except OSError:
                last_report['quality_error']=True
            save_page=test is None and not stop_event.is_set()
            toast_msg,success=field.summary(last_report,wanted_laser,last_ack)
            toast_until=time.monotonic()+5
            if save_page:
                hud=image.Image(W,H,image.Format.FMT_RGB888,bg=C_BG)
                hud67.saved(hud,W,H,draw_rounded_rect,draw_centered_text,palette,last_report,last_session,last_ack,net)
                disp.show(hud)
                toast_msg=""
        test=None
        last_check=0.


    try:
        hardware.open()
        disp = display.Display()
        W, H = disp.width(), disp.height()
        ts = touchscreen.TouchScreen()

        splash = image.Image(W, H, image.Format.FMT_RGB888, bg=C_BG)
        splash.draw_string(24, H // 2 - 20, "松果智能量房仪   /   正在准备相机和惯性传感器" if use_zh else "Starting Camera, IMU & L1-40...", C_CYAN, scale=1.0)
        disp.show(splash)

        cam_w, cam_h = 640, 480
        from sensor63 import Sensor
        cam=Sensor()
        actual_exp,actual_gain=cam.exp,cam.gain
        # Sensor() returns only after the child has warmed up the camera.
        # Keep the laser gated since hardware.open(), start I2C only now.
        hardware.start_keys()

        imu_proc = subprocess.Popen(
            [IMU_BIN, "--odr", "208", "--poll-us", "10000"],
            stdout=subprocess.PIPE,
            stderr=sys.stderr,
            bufsize=0,
        )

        def imu_loop():
            buf = bytearray()
            fd = imu_proc.stdout.fileno()
            decim = 0
            while not stop_event.is_set():
                chunk = os.read(fd, IMU_SAMPLE_SIZE * 32)
                if not chunk:
                    break
                buf.extend(chunk)
                n = len(buf) // IMU_SAMPLE_SIZE
                if n > 0:
                    take = n * IMU_SAMPLE_SIZE
                    payload = bytes(buf[:take])
                    del buf[:take]
                    first_ts = struct.unpack_from("<q", payload, 0)[0]
                    for i in range(n):
                        decim += 1
                        if decim & 1:
                            s_ts, _, ax, ay, az, gx, gy, gz = IMU_SAMPLE.unpack_from(payload, i * IMU_SAMPLE_SIZE)
                            ahrs.update(s_ts, ax, ay, az, gx, gy, gz)
                    with state_lock:
                        imu_ts_hist.append((first_ts, n))
                        rec = recorder_box[0]
                        lvio = live_vio_box[0]
                    if rec is not None:
                        rec.push_imu(first_ts, payload, n)
                    if lvio is not None:
                        lvio.feed_imu(first_ts, payload)

        imu_thread = threading.Thread(target=imu_loop, daemon=True)
        imu_thread.start()

        bar_h=78
        btn_nolight,btn_start,btn_mic,btn_ai_idle,btn_exit_idle=hud67.slots(W,H,(.236,.25,.204,.164,.146))
        btn_sweep,btn_shot,btn_mic_rec,btn_ai_rec,btn_stop=hud67.slots(W,H,(.20,.18,.197,.15,.273))
        btn_time=ui.DURATION

        btn_skip_guide = (W - 96, 68, 82, 34)
        minimap_pip = (W - 204, 66, 190, 150)
        minimap_full = (18, 62, W - 36, 260)
        minimap_colors = {
            "bg": C_BG, "cyan": C_CYAN, "yellow": C_YELLOW,
            "coral": C_RED, "green": C_GREEN,
        }

        layers={}
        raw_idx = 0
        seq = 0
        ui_frame_cnt = 0
        l_err = ""
        timing=collections.defaultdict(lambda: collections.deque(maxlen=512))
        ts_was_down = False
        bat_pct = read_battery_pct()
        last_bat_check = time.monotonic()
        t_app_start = time.monotonic()
        total_imgs_bench = 0
        hud_ms_sum = 0.0
        hud_ms_cnt = 0


        pump=FramePump(cam,stop_event,recorder_box,live_vio_box,state_lock,actual_exp,actual_gain,img_ts_hist,timing)
        last_ui=-1.
        next_probe=0.
        while not stop_event.is_set() and not app.need_exit():
            if duration_s > 0 and (time.monotonic() - t_app_start) >= duration_s:
                break

            try:
                frame,ts_ns,seq,jpg_bytes,frame_rec=pump.next()
            except Exception:
                if stop_event.is_set() or app.need_exit(): break
                raise
            speech.preview(jpg_bytes)
            total_imgs_bench=pump.n
            rec=recorder_box[0]
            lvio=live_vio_box[0]
            now_w=time.monotonic()
            if rec is not frame_rec:
                continue
            if laser_reader is not None:
                laser_reader.heartbeat=now_w
            with state_lock:
                last_imu_stamp=imu_ts_hist[-1][0] if imu_ts_hist else None
            imu_ok=last_imu_stamp is not None and abs(ts_ns-last_imu_stamp)<350000000
            if now_w>=next_probe:
                next_probe=now_w+3.
                latest_space=field.space_mib(DATA_ROOT if os.path.isdir(DATA_ROOT) else VIO_ROOT)
                if rec is None:net=field.net_label()
            if rec is not None and copilot is not None:
                tj=time.monotonic()
                if 0<=latest_space<96:
                    stop_reason="空间不足，导出后再拍"
                if laser_reader is not None and (last_imu_stamp is None or ts_ns-last_imu_stamp>1200000000):
                    stop_reason="IMU 数据中断，请检查设备"
                if laser_reader is not None and laser_reader.expired:
                    stop_reason=(hardware.snapshot().get("reason") or "激光保护触发")+"，核对关光"
                if stop_reason:
                    finish_session()
                    ts_was_down=True
                    continue
                with state_lock:
                    recent=[r for r in laser_recent if r[0]<=now_w]
                    ih=imu_ts_hist[-1] if imu_ts_hist else None
                q=(ahrs.qw,ahrs.qx,ahrs.qy,ahrs.qz)
                imu_ray=rotate_vec_by_quat(q,forward_cam) if ih and abs(ts_ns-ih[0])<350000000 else None
                if rec.failure or now_w>=end_at or (laser_reader is not None and laser_reader.expired) or (review_at is not None and now_w-review_at>17):
                    finish_session()
                    ts_was_down=True
                    continue
                first_review=(not copilot.offered and test is None and not timed_take and end_at-now_w<=45)
                if not copilot.review and (first_review or end_at-now_w<=8.6):
                    shutdown_laser()
                    speech.cancel()
                    copilot.mute68=False
                    review_at=time.monotonic()
                    copilot.offer(review_at-copilot.start)
                    ts_was_down=True
                    continue
                if copilot.busy and not guide_state["captures"] and now_w-copilot.start-copilot.last_open>12:
                    guide_state["active"]=False
                    rec.push_opening_event({"event":"timeout","opening_id":guide_state["opening_id"],"ts_ns":ts_ns})
                    copilot.set_measuring_busy(False)
                old_epoch=copilot.epoch
                copilot.feed(now_w,seq,ts_ns,jpg_bytes,lvio,recent,imu_ray)
                if copilot.epoch!=old_epoch or copilot.pose_lost is not None:
                    manual_offer[0]=None
                    layers.pop("map",None)
                timing['guide'].append(time.monotonic()-tj)
                if ai_enabled and not copilot.cloud:
                    speech.cancel()
                    copilot.mute68=False
                    toast_msg,toast_until='面壁巡检暂停  ·  长按上拨恢复',now_w+4
                ai_enabled=copilot.cloud
            if now_w-last_check>.52:
                last_check=now_w
                status(build="Pinea Survey",zone=ui.room(zone_idx),hardware=hardware.snapshot(),key_test=diagnostic,state=("review" if copilot and copilot.review else "recording") if rec is not None else "idle",session=last_session,
                    grip='field',key_action=last_key_action if now_w-last_key_time<6 else '',calibrated=bool(controls.directions),
                    active_l1=laser_reader is not None,ai_ready=ai_enabled,short_take=short_take,mic=speech.busy,ack=last_ack,screen=[W,H],seq=seq,save_page=save_page,free_mib=latest_space,imu_fresh=imu_ok,
                    info=copilot.report() if copilot else last_report)
            tx, ty, pressed = ts.read()
            events=hardware.events()
            hw=hardware.snapshot()
            mode=('saved' if save_page else 'review' if copilot and copilot.review
                  else 'rec' if rec is not None else 'idle')
            tap=pressed and not ts_was_down
            if not panel69.available(hw) or hw.get('keys')!=[key_sweep] or mode!='rec' or pressed:
                key_sweep=False
            if not panel69.available(hw) or hw.get('keys'):
                l1_confirm=0.
            if diagnostic:
                diag_action=controls.diagnostic(hw,events) if not pressed else ''
                if diag_action=='back' or (tap and in_rect(tx,ty,panel69.EXIT)):
                    diagnostic=False
                    controls.reset()
                    controls.blocked=True
                    last_ui=-1.
                    layers.clear()
                else:
                    if diag_action=='reset' or (tap and in_rect(tx,ty,panel69.RESET)):
                        controls.reset()
                        if not diag_action and rec is None and laser_reader is None:
                            hardware.start_keys()
                            hw=hardware.snapshot()
                    elif diag_action=='commit' and len(controls.learn)==6 and panel69.available(hw):
                        # A long press arrives while the centre is held. Commit only once released.
                        controls.message='松开中键后保存'
                    elif diag_action=='commit':controls.message='请测完六键再保存'
                    elif controls.message=='松开中键后保存' and not hw.get('keys') and not events:
                        controls.commit(hw)
                    elif tap and in_rect(tx,ty,panel69.SAVE):controls.commit(hw)
                    elif not pressed:controls.teach(hw,events)
                    if now_w-last_bat_check>15:
                        bat_pct=read_battery_pct()
                        last_bat_check=now_w
                    if now_w-last_ui>.12 or tap or events:
                        hw['low']=hardware.off()
                        hud=image.Image(W,H,image.Format.FMT_RGB888,bg=C_BG)
                        panel69.draw(hud,draw_rounded_rect,draw_centered_text,palette,hw,bat_pct,
                                     controls,bool(last_ack and not field.acknowledged(last_ack)))
                        disp.show(hud)
                        last_ui=now_w
                ts_was_down=pressed
                continue
            pending=controls.until
            intent=controls.route(mode,hw,events,now_w,pressed or ts_was_down)
            if intent:
                last_key_action,last_key_time=intent,now_w
                if mode=='rec' and intent!='stop':
                    copilot.log(max(0,now_w-copilot.start),'handle_action',action=intent,seq=seq,ts_ns=ts_ns)
            if intent=='help':
                help_until=0. if help_until>now_w else now_w+7.
            elif tap or intent or mode not in ('idle','rec'):
                help_until=0.
            if pending and pressed and intent!='stop':
                # A tap to cancel cannot double as a touch command.
                ts_was_down=True
                last_ui=-1.
                continue
            if mode not in ('rec','idle') or events or speech.busy:
                zone_until=0.
            if tap and now_w<zone_until and intent!='stop':
                idx=ui.select(tx,ty,zone_page)
                zone_until=0.
                if idx!=-1:
                    if idx==-2:
                        zone_page=(zone_page+1)%len(ui.GROUPS)
                        zone_until=now_w+5.
                    else:
                        zone_idx=ui.change(idx-1,copilot if mode=='rec' else None,seq,ts_ns,now_w)
                        toast_msg,toast_until='分区  ·  '+ui.room(zone_idx),now_w+1.9
                    ts_was_down=True
                    last_ui=-1.
                    continue
            if events or hw.get('keys'):
                l1_confirm=ai_confirm=0.
            if events:
                last_ui=-1.
            if intent=='exit' and mode in ('idle','saved'):
                break
            if intent=='unlit' and mode=='idle':
                begin_session(False,600)
                ts_was_down=True
                continue
            if intent in ('room_prev','room_next') and mode in ('idle','rec'):
                zone_idx=ui.step_zone(zone_idx,1 if intent=='room_next' else -1,
                             copilot if mode=='rec' else None,seq,ts_ns,now_w)
                toast_msg,toast_until='分区  ·  '+ui.room(zone_idx),now_w+1.6
                layers.pop('top',None)
            if intent=='ai' and mode in ('idle','rec'):
                toggle_ai_copilot()
            if intent=='map' and mode=='rec':
                minimap_fullscreen[0]=not minimap_fullscreen[0]
            if intent=='sweep' and mode=='rec' and laser_reader and len(hw.get('keys',[]))==1:
                key_sweep=events[0][0] if events[0][0] in hw['keys'] else False
            if mode=='idle' and (intent=='learn' or (tap and in_rect(tx,ty,panel69.TEST))):
                speech.cancel()
                l1_confirm=ai_confirm=0.
                hardware.off()
                controls.reset()
                diagnostic=True
                last_ui=-1.
                toast_msg=''
                ts_was_down=pressed
                continue
            if intent in ('arm','confirm'):
                speech.cancel()
                msg=field.preflight(latest_space,imu_ok,True,last_ack) or hardware.check()
                if msg:
                    controls.cancel()
                    toast_msg,toast_until=msg,now_w+4
                elif intent=='confirm':
                    begin_session(True,600)
                    ts_was_down=True
                    continue
                else:toast_msg=''
            elif intent=='hint':
                toast_msg,toast_until='长按测量约 1 秒，松开后再按中键确认',now_w+3
            elif pending and not controls.until and not pressed:
                toast_msg,toast_until='已取消，未启动激光',now_w+2
            elif intent in ('hide','show','check'):
                minimap_fullscreen[0]=intent!='hide'
                if intent=='check':
                    snap=assistant68.progress(copilot,True)
                    toast_msg,toast_until=snap.get('reason','请核对现场'),now_w+3.
                    if not speech.busy:copilot.say(now_w-copilot.start,snap.get('cue'),'补扫')
            elif intent=='mark' and laser_reader is None:
                manual_notes+=1
                copilot.log(now_w-copilot.start,'field_mark',seq=seq,ts_ns=ts_ns,label=ui.room(zone_idx))
                toast_msg,toast_until='现场位置已记下  ·  '+str(manual_notes),now_w+2.
            elif intent:
                # Reuse ordinary UI actions, keeping the laser interlock independent.
                box={'mic':btn_mic_rec if rec else btn_mic,'mark':btn_shot,'time':btn_time,
                     'save':(432,H-80,200,66),'page':(8,H-80,200,66),
                     'back':(340,H-86,270,68),'switch':(18,H-86,270,68)}.get(intent)
                if box:
                    tx,ty,pressed=box[0]+box[2]//2,box[1]+box[3]//2,True
            if save_page:
                if pressed and not ts_was_down and in_rect(tx,ty,(18,H-86,W-36,68)):
                    if tx<W//2:
                        show_saved_map=not show_saved_map
                        hud=image.Image(W,H,image.Format.FMT_RGB888,bg=C_BG)
                        if show_saved_map:
                            hud67.result_map(hud,W,H,draw_rounded_rect,draw_centered_text,palette,saved_outline,last_session,last_ack)
                        else:
                            hud67.saved(hud,W,H,draw_rounded_rect,draw_centered_text,palette,last_report,last_session,last_ack,net)
                        disp.show(hud)
                    else:
                        save_page=False
                        layers.clear()
                        last_ui=-1.
                ts_was_down=pressed
                continue
            if copilot and copilot.review:
                can_resume=end_at-now_w>10 and (not copilot.laser or (field.acknowledged(last_ack) and not hardware.check()))
                with state_lock:
                    sweep_active[0]=False
                if intent or pending:review_last=-1.
                if not can_resume:
                    controls.cancel()
                    l1_confirm=0.
                if intent=='prev_page':
                    page=(page-1)%max(1,(len(copilot.checklist())+4)//5)
                if intent=='resume_arm' and can_resume and not copilot.laser:
                    controls.cancel()
                    review_at=None
                    copilot.resume(now_w-copilot.start)
                    ts_was_down=True
                    continue
                if intent=='resume_confirm' and can_resume and copilot.laser:
                    tx,ty,pressed=320,H-45,True
                if pressed and not ts_was_down and not (220<=tx<=420 and H-80<=ty<=H-14):
                    l1_confirm=0.
                if pressed and not ts_was_down and H-80<=ty<=H-14:
                    if 8<=tx<=208: page=(page+1)%max(1,(len(copilot.checklist())+4)//5)
                    if 432<=tx<=632:
                        finish_session()
                        ts_was_down=True
                        continue
                    if 220<=tx<=420 and can_resume:
                        if not copilot.laser:
                            review_at=None
                            copilot.resume(now_w-copilot.start)
                            ts_was_down=True
                            continue
                        if intent=='resume_confirm':l1_confirm,allowed=0.,True
                        else:l1_confirm,allowed=field.confirm(l1_confirm,now_w,4.)
                        if allowed:
                            stop_reason=field.preflight(latest_space,imu_ok,True,last_ack) or hardware.check()
                            if stop_reason:
                                finish_session()
                                ts_was_down=True
                                continue
                            try:start_laser(laser_mode,laser_rate)
                            except Exception:
                                stop_reason="检查滑锁和 J103，核对关光"
                                finish_session()
                                ts_was_down=True
                                continue
                            review_at=None
                            copilot.resume(time.monotonic()-copilot.start)
                            ts_was_down=True
                            continue
                ts_was_down=pressed
                if now_w-review_last>.28 or pressed:
                    review_last=now_w
                    hud=image.Image(W,H,image.Format.FMT_RGB888,bg=C_BG)
                    review_draw(hud,None,draw_rounded_rect,draw_centered_text,
                       (C_BG,C_BORDER,C_WHITE,C_GRAY,C_CYAN,C_YELLOW,C_GREEN,C_RED,C_PANEL),
                       W,H,copilot,page,max(now_w-review_at,17-(end_at-now_w)),last_ack,can_resume)
                    if can_resume and copilot.laser and controls.until:
                        hud.draw_rect(0,337,W,43,C_DRED,thickness=-1)
                        draw_centered_text(hud,(8,337,W-16,43),'确认光路安全，松开后短按中键出光补扫  ·  其他键取消',C_WHITE,.79)
                    elif can_resume and copilot.laser and now_w<l1_confirm:
                        hud.draw_rect(0,337,W,43,C_DRED,thickness=-1)
                        hud.draw_string(16,345,"请确认光路安全，再点补扫将开启激光",C_WHITE,scale=.9)
                    disp.show(hud)
                    if can_resume and copilot.laser and controls.until:controls.shown=True
                    if test is not None and now_w-review_at>2 and not getattr(copilot,"shot",False):
                        copilot.shot=True
                        hud.save(os.path.join(rec.session_dir,'review63.jpg'),quality=90)
                continue
            cur_rec = recorder_box[0]
            # A local button initiates speech. Associate marks with the frame at button-down.
            voice=speech.poll()
            spoken=None
            if voice is not None and not controls.until:
                if copilot:copilot.mute68=False
                spoken=assistant68.command(voice.get('action'),cur_rec is not None,listen_rec is cur_rec)
                toast_until=now_w+3.6
                toast_msg=voice.get('message','未识别，请重试')
                if voice.get('source') in ('MiniCPM-o-5.5','MiniCPM-V-4.7-35B-A3B') and cur_rec and copilot and cur_rec is listen_rec:
                    ref=listen_frame or (seq,ts_ns,copilot.epoch)
                    copilot.log(now_w-copilot.start,'omni_reply',seq=ref[0],ts_ns=ref[1],label=ui.room(zone_idx),
                                 text=voice.get('text',''),model=voice['source'],frames=voice.get('frames',0),
                                 check=voice.get('vision'),diagnostics=voice.get('diag',{}),
                                 clip=voice.get('local_cue'),audio_error=bool(voice.get('silent')),
                                 elapsed=voice.get('duration'),reason=voice.get('reason',''),epoch_at_touch=ref[2])
                    if ref[2]!=copilot.epoch:toast_msg='上个视角的回复已留档'
                    copilot.last_voice=now_w-copilot.start
                if spoken=='prompt':
                    toast_msg=field.preflight(latest_space,imu_ok,True,last_ack) or hardware.check() or '准备就绪 · 点激光采集，再确认光路'
                    ai_confirm=l1_confirm=0.
                elif spoken=='idle':toast_msg='请先开始采集'
                elif spoken=='already':toast_msg='已经在采集'
                elif spoken=='expired':toast_msg=''
                elif spoken in ('door','window','check','outline','stop'):
                    t=now_w-copilot.start
                    ref=listen_frame or (seq,ts_ns,copilot.epoch)
                    valid=ref[2]==copilot.epoch
                    queued=(valid and (spoken=='check' or assistant68.same_view(ref[3:] or None,copilot))
                            and assistant68.focus(copilot,spoken,t))
                    copilot.log(t,'command',intent=spoken,frame=ref[0],queued=queued,epoch_at_touch=ref[2])
                    if spoken in ('door','window'):
                        record=dict(event='voice_mark',kind=spoken,seq=ref[0],ts_ns=ref[1],epoch=ref[2])
                        copilot.marks68.append(record)
                        cur_rec.push_opening_event(record)
                        toast_msg=('已标记房门' if spoken=='door' else '已标记窗户')+(' · 请留在原画面待复核' if queued else ' · 本机留档')
                    elif spoken in ('check','outline'):
                        if not guide_state['active']:minimap_fullscreen[0]=True
                        snap=assistant68.progress(copilot,True)
                        toast_msg=snap.get('reason','请核对现场')
                        if spoken=='check':copilot.say(t,snap.get('cue'),'补扫')
                listen_rec=listen_frame=None
                last_ui=-1.
            if spoken=='stop' or intent=='stop' or (cur_rec and pressed and not ts_was_down and in_rect(tx,ty,btn_stop)):
                shutdown_laser()
                speech.cancel()
                copilot.mute68=False
                guide_state["active"]=False
                copilot.set_measuring_busy(False)
                review_at=time.monotonic()
                copilot.offer(review_at-copilot.start)
                page=0
                ts_was_down=pressed
                continue
            if pressed and not ts_was_down and in_rect(tx,ty,btn_mic_rec if cur_rec else btn_mic):
                l1_confirm=ai_confirm=0.
                if speech.busy:
                    speech.cancel()
                    if copilot:copilot.mute68=False
                    toast_msg='语音已取消'
                else:
                    listen_rec=cur_rec
                    listen_frame=(seq,ts_ns,copilot.epoch,copilot.mode,copilot.yaw) if copilot else None
                    if copilot:
                        copilot.poll_player(now_w-copilot.start,True)
                        copilot.mute68=True
                        copilot.log(now_w-copilot.start,'consult_start',seq=seq,ts_ns=ts_ns,
                                     input='grip' if intent=='mic' else 'screen',cloud=bool(ai_enabled))
                    if (speech.begin_live() if ai_enabled else speech.begin()):
                        toast_msg='' 
                    else:
                        if copilot:copilot.mute68=False
                        toast_msg=speech.status
                last_ui=-1.
                toast_until=now_w+3
                ts_was_down=True
                continue
            if pressed and not ts_was_down:
                with state_lock:
                    g_act = guide_state["active"]
                if g_act and in_rect(tx, ty, btn_skip_guide):
                    with state_lock:
                        oid = guide_state["opening_id"]
                        kind_s = guide_state["cn_name"]
                        guide_state["active"] = False
                    if copilot is not None:
                        copilot.set_measuring_busy(False)
                    if cur_rec is not None:
                        cur_rec.push_opening_event({"event": "skipped", "opening_id": oid, "ts_ns": time.monotonic_ns()})
                    toast_msg = f"已跳过 {kind_s}#{oid}" if use_zh else f"SKIPPED #{oid}"
                    toast_until = now_w + 2.0
                    ts_was_down = pressed
                    continue

            if cur_rec is not None:
                holding_sweep = bool(laser_reader and (key_sweep or (pressed and in_rect(tx, ty, btn_sweep))))
                with state_lock:
                    sweep_active[0] = holding_sweep
                if pressed and not ts_was_down:
                    if in_rect(tx, ty, btn_ai_rec):
                        toggle_ai_copilot()
                    elif in_rect(tx,ty,ui.REC_ZONE) and not speech.busy and not g_act:
                        zone_page=0
                        zone_until=now_w+5.
                        last_ui=-1.
                    elif laser_reader is None and in_rect(tx,ty,btn_sweep):
                        manual_notes+=1
                        copilot.log(now_w-copilot.start,'field_mark',seq=seq,ts_ns=ts_ns,label=ui.room(zone_idx))
                        toast_msg,toast_until='已记录当前位置  ·  '+str(manual_notes),now_w+2.
                    elif laser_reader is None and in_rect(tx,ty,btn_shot):
                        minimap_fullscreen[0]=True
                        snap=assistant68.progress(copilot,True)
                        toast_msg,toast_until=snap.get('reason','请核对现场'),now_w+3.
                        if not speech.busy:copilot.say(now_w-copilot.start,snap.get('cue'),'补扫')
                    elif not speech.busy and manual_offer[0] and now_w-manual_offer[0][0]<8 and H-bar_h-40<=ty<H-bar_h:
                        on_ai_opening_detected(*manual_offer[0][1:])
                        manual_offer[0]=None
                    elif not g_act and in_rect(tx, ty, minimap_full if minimap_fullscreen[0] else minimap_pip):
                        minimap_fullscreen[0] = not minimap_fullscreen[0]
                    elif laser_reader and in_rect(tx, ty, btn_shot):
                        with state_lock:
                            recent_ok = [r for r in laser_recent if (now_w - r[0]) <= 0.80 and r[2] > 100]
                            g_act = guide_state["active"]
                        if recent_ok:
                            dists = sorted(r[2] for r in recent_ok)
                            med_mm = dists[len(dists) // 2]
                            mid_sample = recent_ok[-1]
                            shot_ts = time.monotonic_ns()
                            cur_rec.push_laser(shot_ts, med_mm, mid_sample[3], mid_sample[4], mid_sample[5], flags=2)
                            bp = ahrs.beam_pitch_deg(calib["u_imu"])
                            dh = (med_mm / 1000.0) * math.cos(math.radians(bp))
                            if g_act:
                                q_now = (ahrs.qw, ahrs.qx, ahrs.qy, ahrs.qz)
                                ray_w = rotate_vec_by_quat(q_now, calib["u_imu"])
                                d_m = med_mm / 1000.0
                                pt_rel = (ray_w[0] * d_m, ray_w[1] * d_m, ray_w[2] * d_m)
                                with state_lock:
                                    step_idx = len(guide_state["captures"])
                                    step_key, step_cn = guide_state["steps"][step_idx]
                                    oid = guide_state["opening_id"]
                                    g_kind = guide_state["kind"]
                                    g_cn = guide_state["cn_name"]
                                    cap_rec = {
                                        "event": "anchor_shot",
                                        "opening_id": oid,
                                        "kind": g_kind,
                                        "step": step_key,
                                        "step_cn": step_cn,
                                        "ts_ns": shot_ts,
                                        "dist_mm": int(med_mm),
                                        "pitch_deg": round(bp, 2),
                                        "quat_wxyz": [round(x, 5) for x in q_now],
                                        "pt_rel_m": [round(x, 4) for x in pt_rel],
                                    }
                                    guide_state["captures"].append(cap_rec)
                                    done_all = len(guide_state["captures"]) >= len(guide_state["steps"])
                                    caps_copy = list(guide_state["captures"])
                                    if done_all:
                                        guide_state["active"] = False
                                cur_rec.push_opening_event(cap_rec)
                                if done_all:
                                    if copilot is not None:
                                        copilot.set_measuring_busy(False)
                                    by_k = {c["step"]: c["pt_rel_m"] for c in caps_copy}
                                    est_w = 0.0
                                    est_h = 0.0
                                    if "left" in by_k and "right" in by_k:
                                        pL, pR = by_k["left"], by_k["right"]
                                        est_w = math.hypot(pR[0] - pL[0], pR[1] - pL[1])
                                    if "bottom" in by_k and "top" in by_k:
                                        est_h = abs(by_k["top"][2] - by_k["bottom"][2])
                                    cur_rec.push_opening_event({
                                        "event": "opening_complete",
                                        "opening_id": oid,
                                        "kind": g_kind,
                                        "ts_ns": shot_ts,
                                        "est_width_m": round(est_w, 3),
                                        "est_height_m": round(est_h, 3),
                                    })
                                    h_s = f" 高{est_h:.2f}m" if est_h > 0.1 else ""
                                    toast_msg = f"✓ {g_cn}#{oid} 完成! 约宽{est_w:.2f}m{h_s}" if use_zh else f"OK {g_kind}#{oid} W={est_w:.2f}m"
                                    toast_until = now_w + 4.0
                                else:
                                    toast_msg = f"✓ 已标 {step_cn} ({med_mm/1000.0:.2f}m)" if use_zh else f"OK {step_key} {med_mm/1000.0:.2f}m"
                                    toast_until = now_w + 1.8
                            else:
                                n_sh_now = cur_rec.wall_shot_count + 1
                                d_raw = med_mm / 1000.0
                                toast_msg = (
                                    f"已标记斜距 {d_raw:.3f} m"
                                    if use_zh
                                    else f"OK SHOT #{n_sh_now}: {d_raw:.2f}m"
                                )
                                toast_until = now_w + 2.0
                        else:
                            toast_msg = "激光未锁定，请对准框边再标点" if use_zh else "NO LASER LOCK FOR SHOT"
                            toast_until = now_w + 1.5
            else:
                if sweep_active[0]:
                    with state_lock:
                        sweep_active[0] = False
                if pressed and not ts_was_down:
                    if not in_rect(tx,ty,btn_start):l1_confirm=0.
                    if not in_rect(tx,ty,btn_ai_idle):ai_confirm=0.
                    if in_rect(tx, ty, btn_exit_idle):
                        break
                    elif in_rect(tx, ty, btn_ai_idle):
                        toggle_ai_copilot()
                        last_ui=-1.
                    elif in_rect(tx,ty,ui.ZONE):
                        zone_page=0
                        zone_until=now_w+5.
                        last_ui=-1.
                    elif in_rect(tx,ty,btn_time):
                        short_take=not short_take
                        toast_msg='下段 70 秒 · 最后约 9 秒关光复核' if short_take else '下段最长 10 分钟，可提前保存'
                        toast_until=now_w+3.
                        last_ui=-1.
                    elif in_rect(tx,ty,btn_nolight):
                        l1_confirm=0.
                        begin_session(False,600)
                        ts_was_down=True
                        continue
                    elif in_rect(tx, ty, btn_start):
                        msg=field.preflight(latest_space,imu_ok,True,last_ack) or hardware.check()
                        if msg:
                            l1_confirm=0.
                            toast_msg=msg
                            toast_until=now_w+5
                        else:
                            l1_confirm,allowed=field.confirm(l1_confirm,now_w)
                            toast_msg=""
                            last_ui=-1.
                            if allowed:
                                begin_session(True,600)
                                ts_was_down=True
                                continue
            ts_was_down = pressed

            ui_frame_cnt += 1
            # Ease UI work during recovery or backlog. Leave the camera producer
            # and raw recorder at full speed and poll touch on every iteration.
            busy_vio=lvio is not None and (field.issue(lvio) or lvio.guard63.lost_at is not None
                       or getattr(lvio,'_in_q',None) is not None and lvio._in_q.qsize()>10)
            if now_w-last_ui < (.21 if busy_vio else .115 if cur_rec is not None else .085):
                continue
            last_ui=now_w

            if now_w - last_bat_check > 15.0:
                bat_pct = read_battery_pct()
                last_bat_check = now_w

            beam_pitch = ahrs.beam_pitch_deg(forward_cam)
            with state_lock:
                l_mm = latest_laser_mm
                l_age = now_w - latest_laser_wall if latest_laser_wall > 0 else 99.0
                l_hist = list(laser_ts_hist)
                cur_rec = recorder_box[0]
                is_sweeping = sweep_active[0]

            l_hz = 0.0
            if len(l_hist) >= 2 and l_age < 1.2:
                dt_l = (l_hist[-1] - l_hist[0]) * 1e-9
                if dt_l > 0.05:
                    l_hz = (len(l_hist) - 1) / dt_l
            c_fps = 0.0
            if len(img_ts_hist) >= 2:
                dt_c = (img_ts_hist[-1] - img_ts_hist[0]) * 1e-9
                if dt_c > 0.05:
                    c_fps = (len(img_ts_hist) - 1) / dt_c

            t_hud0 = time.monotonic()
            hud=image.from_bytes(cam_w,cam_h,image.Format.FMT_JPEG,jpg_bytes).to_format(image.Format.FMT_RGB888)
            if W!=cam_w or H!=cam_h:
                hud=hud.resize(W,H)

            top_h=56
            running=cur_rec is not None
            duration=int(now_w-cur_rec.start_wall) if running else 0
            tag=(int(now_w*3),running,zone_idx,laser_reader is not None,hw.get('soc'),imu_ok)
            if layers.get('top',())[0:1]==(tag,):
                hud.draw_image(0,0,layers['top'][1])
            else:
                ui.top(hud,draw_rounded_rect,draw_centered_text,palette,hw,bat_pct,c_fps,imu_ok,net,latest_space,running,duration,
                       zone_idx,laser_reader is not None,l_mm,l_age,l_hz,last_ack,copilot.mode if copilot else '')
                layers['top']=(tag,hud.crop(0,0,W,top_h))
            if not running:
                ui.home(hud,draw_rounded_rect,draw_centered_text,palette,short_take,zone_idx,hw,last_ack,
                        imu_ok and latest_space>=192,l1_confirm>now_w,ai_enabled,controls)
            if is_sweeping:
                hud.draw_rect(2, top_h + 2, W - 4, H - bar_h - top_h - 4, C_GREEN, thickness=3)

            # Small level on the right; no fictitious laser aiming mark.
            gx,gy=622,231
            gy_mid=gy
            hud.draw_line(gx,174,gx,288,C_BG,thickness=4)
            hud.draw_line(gx-6,gy,gx+6,gy,C_WHITE,thickness=2)
            hud.draw_circle(gx,gy-int(max(-45.,min(45.,beam_pitch))*1.2),4,C_CYAN,thickness=-1)
            with state_lock:
                g_act = guide_state["active"]
                g_cn = guide_state["cn_name"]
                g_steps = list(guide_state["steps"])
                g_done = len(guide_state["captures"])

            if g_act and g_done < len(g_steps):
                step_cn = g_steps[g_done][1]
                bw, bh = W - 20, 48
                bx, by = 10, top_h + 6
                draw_rounded_rect(hud, bx, by, bw, bh, 12, fill_col=C_BG, border_col=C_YELLOW, border_w=2)
                g_msg = (
                    f"AI发现{g_cn} · 瞄准[{g_done+1}/{len(g_steps)} {step_cn}]按标点"
                    if use_zh
                    else f"AI {g_cn}: AIM [{g_done+1}/{len(g_steps)}] & SHOT"
                )
                hud.draw_string(bx + 14, by + 13, g_msg, C_YELLOW, scale=0.84)
                draw_rounded_rect(hud, *btn_skip_guide, 8, fill_col=C_DRED, border_col=C_RED, border_w=1)
                draw_centered_text(hud, btn_skip_guide, "跳过" if use_zh else "SKIP", C_WHITE, scale=0.80)
            elif cur_rec is not None:
                rec_sec = now_w - cur_rec.start_wall
                if rec_sec < 2.5:
                    rem = int(math.ceil(2.5 - rec_sec))
                    bw, bh = 396, 58
                    bx, by = 12, gy_mid - bh // 2
                    draw_rounded_rect(hud, bx, by, bw, bh, 14, fill_col=C_BG, border_col=C_YELLOW, border_w=2)
                    msg = f"请保持静止 {rem} 秒 · 本地VIO初始化" if use_zh else f"HOLD STILL {rem}s · VIO INIT"
                    draw_centered_text(hud, (bx, by, bw, bh), msg, C_YELLOW, scale=1.0)
                elif is_sweeping:
                    bw, bh = 236, 36
                    bx, by = 12, top_h + 10
                    draw_rounded_rect(hud, bx, by, bw, bh, 18, fill_col=C_BRIGHT_GREEN, border_col=C_WHITE, border_w=1)
                    msg = f"● 正在采墙 ({cur_rec.wall_sweep_count}点)" if use_zh else f"SWEEPING ({cur_rec.wall_sweep_count})"
                    draw_centered_text(hud, (bx, by, bw, bh), msg, C_WHITE, scale=0.84)
                elif toast_msg and now_w < toast_until:
                    bw, bh = 398, 40
                    bx, by = 12, top_h + 10
                    draw_rounded_rect(hud, bx, by, bw, bh, 12, fill_col=C_BG, border_col=C_GREEN, border_w=1)
                    draw_centered_text(hud, (bx, by, bw, bh), toast_msg, C_GREEN, scale=0.82)
                elif rec_sec < 5.5 and laser_reader is not None:
                    bw, bh = 398, 40
                    bx, by = 12, top_h + 10
                    draw_rounded_rect(hud, bx, by, bw, bh, 12, fill_col=C_DGREEN, border_col=C_GREEN, border_w=1)
                    msg = "中键标斜距，测量键停测" if use_zh else "HOLD [SWEEP] OR TAP [SHOT] ON WALLS"
                    draw_centered_text(hud, (bx, by, bw, bh), msg, C_WHITE, scale=0.80)
            elif toast_msg and now_w < toast_until:
                bw, bh = min(W - 44, 500), 38
                bx, by = (W - bw) // 2, 177 if cur_rec is None else 116
                draw_rounded_rect(hud, bx, by, bw, bh, 12, fill_col=C_BG, border_col=C_CYAN, border_w=1)
                draw_centered_text(hud, (bx, by, bw, bh), toast_msg, C_CYAN, scale=0.82)

            if copilot is not None and not g_act:
                full=minimap_fullscreen[0]
                mx,my,mw,mh=minimap_full if full else minimap_pip
                prev=layers.get('map')
                if not prev or prev[2:]!=(full,copilot.epoch,copilot.pose_lost is not None) or now_w-prev[0]>=.45:
                    tile=image.Image(mw,mh,image.Format.FMT_RGB888,bg=C_BG)
                    hud67.preview(tile,(0,0,mw,mh),assistant68.progress(copilot,True),palette,draw_centered_text)
                    layers['map']=(now_w,tile,full,copilot.epoch,copilot.pose_lost is not None)
                hud.draw_image(mx,my,layers["map"][1])
                if full and toast_msg and now_w < toast_until:
                    draw_rounded_rect(hud,18,324,604,35,8,fill_col=C_BG)
                    draw_centered_text(hud,(18,324,604,35),toast_msg,C_CYAN,.84)


            if copilot is not None:
                y=H-bar_h-40
                color=C_YELLOW if copilot.player else C_CYAN
                hint=copilot.current_hint(now_w-copilot.start) or copilot.hud()
                if manual_offer[0] and now_w-manual_offer[0][0]<8:
                    hint="检测到完整门窗 · 点击此条进入手动框边标点"
                if not copilot.player and not field.issue(live_vio_box[0]) and copilot.received and now_w-copilot.start-copilot.last_ai68<6 and not copilot.current_hint(now_w-copilot.start):
                    hint='面壁 · '+copilot.room68+'  /  '+copilot.ai_note+'  ·  '+assistant68.progress(copilot)['reason']
                if copilot.player:
                    hint=copilot.playing_hint()
                tag=(hint,bool(copilot.player))
                if layers.get("tag",(None,))[0]!=tag:
                    strip=image.Image(W-16,34,image.Format.FMT_RGB888,bg=C_BG)
                    draw_rounded_rect(strip,0,0,W-16,34,9,fill_col=C_BG,border_col=color,border_w=1)
                    draw_centered_text(strip,(0,0,W-16,34),tag[0],color,scale=.76 if W>=640 else .60)
                    layers["tag"]=(tag,strip)
                hud.draw_image(8,y,layers["tag"][1])
            if speech.busy:ui.speak_bar(hud,draw_rounded_rect,draw_centered_text,palette,speech)
            layer_key=(speech.busy,running,ai_enabled,is_sweeping,g_act,g_done,g_cn,l1_confirm>now_w,laser_reader is not None)
            old_layer=layers.get("dock")
            if old_layer is not None and old_layer[0]==layer_key:
                hud.draw_image(0,H-bar_h,old_layer[1])
            else:
                buttons=(btn_sweep,btn_shot,btn_mic_rec,btn_ai_rec,btn_stop) if running else (btn_nolight,btn_start,btn_mic,btn_ai_idle,btn_exit_idle)
                shot=f'标{g_done+1}/{len(g_steps)}' if g_act and g_done<len(g_steps) else '记斜距'
                ui.dock(hud,draw_rounded_rect,draw_centered_text,palette,buttons,running,ai_enabled,speech.busy,laser_reader is not None,is_sweeping,l1_confirm>now_w,shot)
                layers["dock"]=(layer_key,hud.crop(0,H-bar_h,W,bar_h))

            if now_w<zone_until:
                ui.selector(hud,draw_rounded_rect,draw_centered_text,palette,zone_idx,zone_page)
            if now_w<help_until and not speech.busy and not controls.until:
                ui.help_card(hud,draw_rounded_rect,draw_centered_text,palette,running,ai_enabled)
            if controls.until and cur_rec is None:
                draw_rounded_rect(hud,8,H-128,W-16,48,9,fill_col=C_DRED,border_col=C_YELLOW)
                draw_centered_text(hud,(8,H-128,W-16,48),'光路安全后短按中键出光  ·  其他键取消  %d 秒'%max(0,math.ceil(controls.until-now_w)),C_WHITE,.85)
            before_show=time.monotonic()
            disp.show(hud)
            if controls.until and cur_rec is None:controls.shown=True
            if cur_rec is not None:
                timing['paint'].append(before_show-t_hud0)
                timing['show'].append(time.monotonic()-before_show)
            hud_ms_sum += (time.monotonic() - t_hud0) * 1000.0
            hud_ms_cnt += 1

        elapsed = max(0.001, time.monotonic() - t_app_start)
        avg_hud_ms = (hud_ms_sum / hud_ms_cnt) if hud_ms_cnt else 0.0
        print(
            f"[vio_scanner] Exit cleanly: screen={W}x{H} elapsed={elapsed:.2f}s "
            f"cam={total_imgs_bench/elapsed:.2f}fps hud_avg={avg_hud_ms:.1f}ms "
            f"laser_samples={laser_reader.sample_count if laser_reader else 0}",
            flush=True,
        )

    finally:
        stop_event.set()
        if copilot is not None:
            copilot.cancel.set()
        shutdown_laser()
        hardware.close()
        speech.close()
        if recorder_box[0] is not None:
            stop_reason="应用退出，已尝试保存"
            try:finish_session()
            except Exception:
                traceback.print_exc()
        status(state="exited",session=last_session,ack=last_ack,active_l1=False,info=last_report)
        if copilot is not None:
            try:
                copilot.stop()
            except Exception:
                pass
        if live_vio_box[0] is not None:
            try:
                live_vio_box[0].stop()
            except Exception:
                pass
            live_vio_box[0] = None
        if recorder_box[0] is not None:
            try:
                recorder_box[0].close()
            except Exception:
                pass
            recorder_box[0] = None
        if imu_proc is not None and imu_proc.poll() is None:
            try:
                imu_proc.send_signal(signal.SIGINT)
                imu_proc.wait(timeout=2.0)
            except Exception:
                try:
                    imu_proc.kill()
                except Exception:
                    pass
        if laser_reader is not None:
            try:
                laser_reader.stop()
            except Exception:
                pass
        if pump is not None:
            pump.stop()
        if cam is not None:
            try:
                cam.close()
            except Exception:
                pass
        if disp is not None:
            try:
                disp.close()
            except Exception:
                pass
        if busy_created and os.path.exists(BUSY_PATH):
            try:
                os.remove(BUSY_PATH)
            except OSError:
                pass


if __name__ == "__main__":
    try:
        param = ""
        try:
            param = (app.get_start_param() or "").strip()
        except Exception:
            pass
        dur = 0.0
        if param == "selftest":
            dur = 6.0
        elif len(sys.argv) > 1 and sys.argv[1].strip():
            try:
                dur = float(sys.argv[1].strip())
            except ValueError:
                dur = 0.0
        run_scanner(duration_s=dur)
    except Exception:
        with open("/root/vio_capture/last_crash.log", "w", encoding="utf-8") as _ef:
            _ef.write(traceback.format_exc())
        raise
