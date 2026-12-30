#!/usr/bin/env python3
"""
Motian L1-40 (MyAntenna) Laser Rangefinder UART reader for PineCam (MaixCAM2).
Matches the exact protocol verified on the user's L1-40 module:
- Default baud: 38400 8N1
- Fast ~20 Hz continuous mode: iHALT -> iSET:7,20 -> iLD:1 -> iFACM
- Precision continuous mode:   iHALT -> iLD:1 -> iACM
- Clean stop on exit:          iHALT -> iLD:0
- Strict dual parser (never confuses SQ quality or ErXX error codes with distance):
    1) Binary frame: B4 69 04 <u32_be_mm> <xor_checksum> (8 bytes)
    2) ASCII line:   strictly "D=<val>(m|cm|mm)[,<SQ>]#" or "<val>(m|cm|mm)"
- Uses Linux termios directly (no pyserial dependency) + maix.pinmap auto-config.
"""

import argparse
import os
import re
import select
import signal
import struct
import sys
import termios
import threading
import time
from typing import Callable, Optional, Tuple

# 20 bytes: ts_ns (int64), distance_mm (int32), seq (int32), source (uint8), flags (uint8), quality (uint16)
LASER_SAMPLE_STRUCT = struct.Struct("<qiiBBH")
LASER_SRC_B469 = 1
LASER_SRC_ASCII = 2

UART_PINMAP = {
    "/dev/ttyS1": ("A30", "UART1_TX", "A31", "UART1_RX"),
    "/dev/ttyS2": ("B0", "UART2_TX", "B1", "UART2_RX"),
    "/dev/ttyS3": ("B2", "UART3_TX", "B3", "UART3_RX"),
    "/dev/ttyS4": ("A21", "UART4_TX", "A22", "UART4_RX"),
}

BAUD_MAP = {
    9600: termios.B9600,
    19200: termios.B19200,
    38400: termios.B38400,
    57600: termios.B57600,
    115200: termios.B115200,
}

# Reject command echoes, status replies, and any L1 error frames (Er10, ERR255, E=15, D=---m, etc.)
_REJECT_LINE_RE = re.compile(
    r"(?:^\s*(?:i(?:HALT|LD|SET|FACM|ACM|SM|GET)|OK|STOP|LASER|FAIL|BUSY)\b|(?:\bEr\d+|\bERR\d*|\bE\s*=\s*\d+|---))",
    re.IGNORECASE,
)
_ERROR_CODE_RE = re.compile(r"\b(Er\d+|ERR\d*|E\s*=\s*\d+)\b", re.IGNORECASE)
# Exact Motian L1 ASCII frame: e.g. "D=0.174m,523#" or "D=1234mm,120#"
_MOTIAN_D_RE = re.compile(
    r"D\s*=\s*(\d+(?:\.\d+)?)\s*(mm|cm|m)\b(?:\s*,\s*(\d+))?",
    re.IGNORECASE,
)
# Fallback explicit-unit standalone line: e.g. "0.174m" or "174mm" (bare numbers rejected!)
_EXPLICIT_UNIT_RE = re.compile(
    r"^\s*(\d+(?:\.\d+)?)\s*(mm|cm|m)\s*(?:,\s*(\d+))?\s*#?\s*$",
    re.IGNORECASE,
)


def configure_uart_pinmap(uart_dev: str) -> None:
    if uart_dev not in UART_PINMAP:
        return
    try:
        from maix import pinmap
        tx_pin, tx_fn, rx_pin, rx_fn = UART_PINMAP[uart_dev]
        pinmap.set_pin_function(tx_pin, tx_fn)
        pinmap.set_pin_function(rx_pin, rx_fn)
        print(f"[laser] pinmap set: {tx_pin}->{tx_fn}, {rx_pin}->{rx_fn} ({uart_dev})", flush=True)
    except Exception as e:
        print(f"[laser] warning: pinmap setup skipped/failed for {uart_dev}: {e}", file=sys.stderr, flush=True)


def accept_mm(mm: float) -> bool:
    return 20.0 <= mm <= 200000.0


def _convert_unit_mm(val: float, unit: str) -> float:
    u = unit.lower()
    if u == "m":
        return val * 1000.0
    if u == "cm":
        return val * 10.0
    return val


def parse_b469_buffer(buf: bytearray) -> Tuple[Optional[int], int]:
    last_mm = None
    consume_to = 0
    i = 0
    n = len(buf)
    while i + 8 <= n:
        if buf[i] == 0xB4 and buf[i + 1] == 0x69 and buf[i + 2] == 0x04:
            xor_sum = 0
            for b in buf[i : i + 7]:
                xor_sum ^= b
            if xor_sum == buf[i + 7]:
                mm = (buf[i + 3] << 24) | (buf[i + 4] << 16) | (buf[i + 5] << 8) | buf[i + 6]
                if accept_mm(float(mm)):
                    last_mm = int(mm)
                consume_to = i + 8
                i += 8
                continue
        i += 1
    return last_mm, consume_to


def parse_ascii_line(line: str) -> Tuple[Optional[int], int]:
    """
    Strictly parse Motian L1-40 ASCII measurement line.
    Returns (distance_mm_or_None, signal_quality_u16).
    """
    if not line or _REJECT_LINE_RE.search(line):
        return None, 0

    m = _MOTIAN_D_RE.search(line)
    if not m:
        m = _EXPLICIT_UNIT_RE.match(line)
    if not m:
        return None, 0

    try:
        val = float(m.group(1))
    except ValueError:
        return None, 0
    mm = _convert_unit_mm(val, m.group(2))
    if not accept_mm(mm):
        return None, 0
    sq = int(m.group(3)) if m.group(3) else 0
    sq = max(0, min(65535, sq))
    return int(round(mm)), sq


class L1LaserReader:
    def __init__(
        self,
        dev: str = "/dev/ttyS3",
        baud: int = 38400,
        mode: str = "normal",
        rate_hz: int = 10,
        on_sample: Optional[Callable[[int, int, int, int, int], None]] = None,
    ):
        self.dev = dev
        self.baud = baud
        self.mode = mode  # "normal" (~8.6Hz precision iACM + SQ), "fast" (10/20Hz iFACM), "listen" (no TX)
        self.rate_hz = rate_hz
        self.on_sample = on_sample
        self._fd: Optional[int] = None
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self.sample_count = 0
        self.invalid_count = 0
        self.recovery_count = 0
        self.last_mm = -1
        self.last_sq = 0
        self.last_ts_ns = 0
        self.last_error_code = ""
        self.last_error_wall = 0.0
        self.last_raw_line = ""
        self.last_raw_wall = 0.0
        self.rx_bytes = 0
        self.watchdog_silent_s = 5.0
        self.watchdog_cooldown_s = 6.5

    def _open_serial(self) -> int:
        if self.baud not in BAUD_MAP:
            raise ValueError(f"Unsupported baud rate: {self.baud}")
        configure_uart_pinmap(self.dev)
        fd = os.open(self.dev, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        attrs = termios.tcgetattr(fd)
        attrs[0] = 0
        attrs[1] = 0
        attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        attrs[3] = 0
        b = BAUD_MAP[self.baud]
        attrs[4] = b
        attrs[5] = b
        attrs[6][termios.VMIN] = 0
        attrs[6][termios.VTIME] = 0
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
        termios.tcflush(fd, termios.TCIOFLUSH)
        return fd

    def _write_cmd(self, cmd: str, wait_s: float = 0.0) -> None:
        if self._fd is None:
            return
        os.write(self._fd, (cmd + "\r\n").encode("ascii"))
        termios.tcdrain(self._fd)
        if wait_s > 0:
            time.sleep(wait_s)

    def _send_wait_ok(self, cmd: str, timeout_s: float = 2.5) -> bytes:
        """
        Send an ASCII command and wait until L1-40 replies 'OK' (or timeout).
        Critical for Motian L1-40: iHALT during continuous measurement takes
        0.95s - 2.0s to finish the in-flight phase capture and emit STOP/OK.
        Sending iLD:1/iFACM before OK arrives causes the module to drop iFACM.
        """
        if self._fd is None:
            return b""
        os.write(self._fd, (cmd + "\r\n").encode("ascii"))
        termios.tcdrain(self._fd)
        t0 = time.monotonic()
        buf = bytearray()
        while (time.monotonic() - t0) < timeout_s:
            rlist, _, _ = select.select([self._fd], [], [], 0.04)
            if not rlist:
                continue
            try:
                chunk = os.read(self._fd, 256)
            except BlockingIOError:
                continue
            except OSError:
                break
            if not chunk:
                continue
            buf.extend(chunk)
            if b"OK" in buf:
                # Drain any trailing CRLF bytes cleanly
                time.sleep(0.02)
                try:
                    termios.tcflush(self._fd, termios.TCIFLUSH)
                except OSError:
                    pass
                return bytes(buf)
        try:
            termios.tcflush(self._fd, termios.TCIFLUSH)
        except OSError:
            pass
        return bytes(buf)

    def _start_continuous(self, set_rate: bool = True) -> None:
        if self._fd is None or self.mode == "listen":
            return
        self._send_wait_ok("iHALT", timeout_s=2.6)
        if set_rate and self.mode == "fast":
            self._send_wait_ok(f"iSET:7,{self.rate_hz}", timeout_s=1.0)
        self._send_wait_ok("iLD:1", timeout_s=1.0)
        self._write_cmd("iFACM" if self.mode == "fast" else "iACM", 0.0)

    def start(self) -> None:
        self._fd = self._open_serial()
        self._start_continuous(set_rate=True)
        self._stop.clear()
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()
        rate_note = f"/{self.rate_hz}Hz" if self.mode == "fast" else ""
        print(
            f"[laser] Started L1-40 on {self.dev} @ {self.baud}bps "
            f"(mode={self.mode}{rate_note}, watchdog={self.watchdog_silent_s:.1f}s/{self.watchdog_cooldown_s:.1f}s)",
            flush=True,
        )

    def _emit(self, ts_ns: int, mm: int, src: int, quality: int) -> None:
        seq = self.sample_count
        self.sample_count += 1
        self.last_mm = mm
        self.last_sq = quality
        self.last_ts_ns = ts_ns
        self.last_error_code = ""
        if self.on_sample is not None:
            self.on_sample(ts_ns, mm, seq, src, quality)

    def _maybe_watchdog_recover(self, now_s: float, last_valid_s: float, last_kick_s: float, reason: str,
                                bin_buf: bytearray, ascii_buf: list) -> float:
        if self.mode == "listen":
            return last_kick_s
        if (now_s - last_valid_s) > self.watchdog_silent_s and (now_s - last_kick_s) > self.watchdog_cooldown_s:
            self.recovery_count += 1
            bin_buf.clear()
            ascii_buf.clear()
            try:
                self._start_continuous(set_rate=False)
                print(
                    f"[laser] Watchdog recovery #{self.recovery_count} ({reason}, "
                    f"silent>{self.watchdog_silent_s:.1f}s)",
                    flush=True,
                )
            except OSError:
                pass
            # Start cooldown AFTER _start_continuous finishes waiting for iHALT OK,
            # so L1-40 gets a full >6.5s window to finish its 1.6-2.9s phase lock!
            return time.monotonic()
        return last_kick_s

    def _loop(self) -> None:
        bin_buf = bytearray()
        ascii_buf = []
        assert self._fd is not None
        last_valid_s = time.monotonic()
        last_kick_s = last_valid_s
        while not self._stop.is_set():
            rlist, _, _ = select.select([self._fd], [], [], 0.05)
            now_s = time.monotonic()
            if not rlist:
                last_kick_s = self._maybe_watchdog_recover(
                    now_s, last_valid_s, last_kick_s, "no rx", bin_buf, ascii_buf
                )
                continue
            try:
                data = os.read(self._fd, 256)
            except BlockingIOError:
                continue
            except OSError:
                break
            if not data:
                continue
            self.rx_bytes += len(data)
            rx_ts_ns = time.monotonic_ns()

            # 1) Binary B4 69 04 path
            bin_buf.extend(data)
            if len(bin_buf) > 512:
                del bin_buf[:-256]
            b_mm, consumed = parse_b469_buffer(bin_buf)
            if consumed > 0:
                del bin_buf[:consumed]
            if b_mm is not None:
                last_valid_s = now_s
                self._emit(rx_ts_ns, b_mm, LASER_SRC_B469, 0)

            # 2) Strict ASCII line path
            got_valid = False
            for byte in data:
                if byte in (10, 13):
                    if ascii_buf:
                        line = "".join(ascii_buf)
                        ascii_buf.clear()
                        a_mm, sq = parse_ascii_line(line)
                        if a_mm is not None:
                            got_valid = True
                            self._emit(rx_ts_ns, a_mm, LASER_SRC_ASCII, sq)
                        elif line.strip():
                            self.invalid_count += 1
                            s_clean = line.strip()[:32]
                            self.last_raw_line = s_clean
                            self.last_raw_wall = now_s
                            em = _ERROR_CODE_RE.search(line)
                            if em:
                                self.last_error_code = em.group(1).replace(" ", "")
                                self.last_error_wall = now_s
                elif 32 <= byte <= 126:
                    if len(ascii_buf) >= 160:
                        del ascii_buf[:80]
                    ascii_buf.append(chr(byte))
            if got_valid:
                last_valid_s = now_s
            else:
                last_kick_s = self._maybe_watchdog_recover(
                    now_s, last_valid_s, last_kick_s, "only errors", bin_buf, ascii_buf
                )

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=3.5)
            self._thread = None
        if self._fd is not None:
            try:
                if self.mode != "listen":
                    self._send_wait_ok("iHALT", timeout_s=2.4)
                    self._send_wait_ok("iLD:0", timeout_s=0.6)
            except OSError:
                pass
            try:
                os.close(self._fd)
            except OSError:
                pass
            self._fd = None


def main() -> int:
    ap = argparse.ArgumentParser(description="Standalone L1-40 UART test on PineCam")
    ap.add_argument("--uart", default="/dev/ttyS3", help="UART device (default /dev/ttyS3 = B2/B3)")
    ap.add_argument("--baud", type=int, default=38400)
    ap.add_argument("--mode", choices=["fast", "normal", "listen"], default="normal")
    ap.add_argument("--rate", type=int, default=10, help="Fast mode iFACM rate (10 or 20 Hz)")
    ap.add_argument("--bench", type=float, default=5.0, help="Run duration in seconds")
    args = ap.parse_args()

    ts_list = []
    mm_list = []
    sq_list = []

    def cb(ts_ns: int, mm: int, seq: int, src: int, sq: int):
        ts_list.append(ts_ns)
        mm_list.append(mm)
        sq_list.append(sq)
        tag = "B469" if src == LASER_SRC_B469 else "ASCII"
        print(f"  seq={seq:4d} ts={ts_ns} dist={mm:5d} mm ({mm/1000.0:.3f} m) sq={sq:4d} [{tag}]", flush=True)

    stop_flag = False

    def _sig(s, f):
        nonlocal stop_flag
        stop_flag = True

    signal.signal(signal.SIGINT, _sig)
    signal.signal(signal.SIGTERM, _sig)

    reader = L1LaserReader(dev=args.uart, baud=args.baud, mode=args.mode, rate_hz=args.rate, on_sample=cb)
    try:
        reader.start()
        t0 = time.monotonic()
        while not stop_flag and (time.monotonic() - t0) < args.bench:
            time.sleep(0.05)
    finally:
        reader.stop()

    print(f"[laser] Done: valid={len(mm_list)} rejected={reader.invalid_count} in {args.bench:.1f}s")
    if len(ts_list) >= 2:
        dts = [(ts_list[i] - ts_list[i - 1]) / 1e6 for i in range(1, len(ts_list))]
        mean_dt = sum(dts) / len(dts)
        print(
            f"[laser] Rate={1000.0/mean_dt:.2f}Hz dt_ms(mean={mean_dt:.2f} min={min(dts):.2f} max={max(dts):.2f}) "
            f"dist_mm(min={min(mm_list)} max={max(mm_list)}) sq(min={min(sq_list)} max={max(sq_list)})"
        )
    elif len(mm_list) == 0:
        print("[laser] No valid frames received (check TX/RX crossover, common GND, and L1-40 power rail).")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
