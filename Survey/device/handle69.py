"""RM01 RunLock R2. A single polling worker reads two known I²C devices.

No scan, configuration writes, GPIO outputs, power sequencing or laser control.
Register-pointer bytes precede the repeated-start reads. P6 / SYS_WAKE always
stays an input. SW1 and SW5 do not have digital readbacks on this board.

References: TCA9534 datasheet tables 2/3, MAX17048 tables 2 and Fig. 16,
Linux i2c-dev I2C_RDWR ABI. Bus and addresses follow the R2 netlists.
"""
from collections import deque
import ctypes as ct
import os
import threading
import time


BUS = '/dev/i2c-7'
IO, GAUGE = 0x20, 0x36
NAMES = ('MEAS', 'OK', 'NEXT', 'PREV', 'UP', 'DOWN')
POLL, DEBOUNCE, NEUTRAL = .016, .035, .120
LONG, STALE, ACTION_TTL = .95, .18, .25
I2C_SLAVE, I2C_RDWR, I2C_M_RD = 0x0703, 0x0707, 0x0001


class _Msg(ct.Structure):
    _fields_ = [('addr', ct.c_uint16), ('flags', ct.c_uint16),
                ('length', ct.c_uint16), ('buf', ct.POINTER(ct.c_uint8))]


class _Request(ct.Structure):
    _fields_ = [('msgs', ct.POINTER(_Msg)), ('nmsgs', ct.c_uint32)]


class _Bus:
    """Own one descriptor in the worker only. Never force a kernel driver off."""
    def __init__(self):
        import fcntl  # Not available in the desktop simulator.
        self._ioctl = fcntl.ioctl
        self.fd = os.open(BUS, os.O_RDWR | os.O_CLOEXEC)
        self._address = None

    def read(self, address, reg):
        if address == IO and reg in (0, 2, 3):
            n = 1
        elif address == GAUGE and reg in (2, 4):
            n = 2
        else:
            raise ValueError('unexpected register')
        if self._address != address:
            self._ioctl(self.fd, I2C_SLAVE, address)
            self._address = address
        ptr, data = (ct.c_uint8 * 1)(reg), (ct.c_uint8 * n)()
        msgs = (_Msg * 2)(_Msg(address, 0, 1, ptr), _Msg(address, I2C_M_RD, n, data))
        req = _Request(msgs, len(msgs))
        if self._ioctl(self.fd, I2C_RDWR, req, True) != 2:
            raise OSError('incomplete combined read')
        return int.from_bytes(data, 'big')

    def close(self):
        os.close(self.fd)


def _read_keys(bus):
    # Reject legacy firmware's 0x8F configuration. On R2 it drives two keys
    # and the IP5310 wake line. This reader is intentionally unable to fix it.
    if bus.read(IO, 3) != 0xff or bus.read(IO, 2) != 0:
        raise ValueError('按键配置异常')
    return bus.read(IO, 0)


def _read_battery(bus):
    # MAX17048 returns two MSB-first bytes per register. Missing or corrupt
    # data must not be interpreted as a depleted battery.
    v, soc = bus.read(GAUGE, 2), bus.read(GAUGE, 4)
    volts = v * .000078125
    if not 2.0 <= volts <= 4.6 or not 0 <= soc <= 105 * 256:
        raise ValueError('电量数据异常')
    return min(100, (soc + 128) // 256), round(volts, 3)


class _Keys:
    """Accept only one unambiguous contact per gesture and one event per hold."""
    def __init__(self):
        self.ready = False
        self.stable = 0
        self.candidate = None
        self.active = 0
        self.sent = False
        self.since = self.began = 0.

    def update(self, raw, now):
        mask = ~raw & 0x3f
        if mask != self.candidate:
            self.candidate, self.since = mask, now
        # Reject chords even if the second contact lasts only a single poll.
        if mask & (mask - 1) or (self.active and mask and mask != self.active):
            self.ready = False
            self.active = 0
        if now - self.since < DEBOUNCE:
            return None
        self.stable = mask
        if not self.ready:
            if not mask and now - self.since >= NEUTRAL:
                self.ready = True
            return None
        if not mask:
            ended = self.active
            self.active = 0
            if ended and not self.sent and self.since - self.began < LONG:
                return NAMES[ended.bit_length() - 1], 'short'
        elif not self.active:
            self.active, self.began, self.sent = mask, self.since, False
        elif not self.sent and now - self.began >= LONG:
            self.sent = True
            return NAMES[mask.bit_length() - 1], 'long'
        return None


class Handle:
    """All I/O is in a daemon thread. UI methods only copy a small RAM snapshot.

    prepare() sets up the board's A8/A9 pinmux. It runs once before opening
    the bus. Returning False or raising an exception keeps the reader disabled.
    """
    def __init__(self, prepare=None):
        self._prepare = prepare
        self._lock = threading.Lock()
        self._done = threading.Event()
        self._worker = None
        self._events = deque(maxlen=8)
        self._last = None
        self._offline('等待手柄')

    def start(self):
        with self._lock:
            if self._done.is_set() or self._worker is not None:
                return
            self._worker = threading.Thread(target=self._run, name='rm01-keys', daemon=True)
            self._worker.start()

    def _offline(self, message):
        with self._lock:
            self._keys = _Keys()
            self._raw = self._soc = self._volts = None
            self._events.clear()
            self._error = message

    def _sample(self, raw, now):
        with self._lock:
            if self._done.is_set():
                return
            if self._last is None or not 0 <= now - self._last <= STALE:
                self._keys = _Keys()
                self._soc = self._volts = None
                self._events.clear()
            self._raw, self._last = raw, now
            action = self._keys.update(raw, now)
            if action:
                self._events.append((now, action))
            if not self._keys.ready:
                self._events.clear()
            self._error = '' if self._keys.ready else '请松开按键'

    def _run(self):
        if self._prepare:
            try:
                if self._prepare() is False:
                    raise ValueError('pinmux')
            except Exception:
                self._offline('手柄引脚未就绪')
                return
        while not self._done.is_set():
            bus = None
            try:
                bus = _Bus()
                battery_due = time.monotonic() + 1.1  # allow gauge power-on settling
                while not self._done.is_set():
                    started = time.monotonic()
                    raw = _read_keys(bus)
                    now = time.monotonic()
                    if now - started > STALE:
                        raise OSError('stale input')
                    self._sample(raw, now)
                    if now >= battery_due and not self._done.is_set():
                        try:
                            pair = _read_battery(bus)
                        except (OSError, ValueError):
                            pair = None, None
                        with self._lock:
                            self._soc, self._volts = pair
                        battery_due = now + 2.
                    self._done.wait(max(.002, POLL - (time.monotonic() - started)))
            except ValueError:
                self._offline('按键配置异常')
            except Exception:
                self._offline('按键通信中断，请点重测')
            finally:
                if bus is not None:
                    try:
                        bus.close()
                    except OSError:
                        pass
            self._done.wait(.75)

    def _fresh(self, now):
        return (self._raw is not None and not self._done.is_set() and
                self._last is not None and 0 <= now - self._last <= STALE)

    def snapshot(self):
        with self._lock:
            now = time.monotonic()
            online = self._fresh(now)
            error = self._error
            if self._done.is_set():
                error = '手柄已停用'
            elif not online and self._raw is not None:
                error = '手柄无响应'
            return dict(online=online, ready=online and self._keys.ready,
                        age=round(now - self._last, 3) if self._last is not None else None,
                        raw=self._raw if online else None,
                        keys=[k for i,k in enumerate(NAMES) if self._keys.stable & (1 << i)] if online else [],
                        soc=self._soc if online else None, volts=self._volts if online else None,
                        alert=not bool(self._raw & 128) if online else None, error=error)

    def events(self):
        with self._lock:
            now = time.monotonic()
            events = []
            if self._fresh(now) and self._keys.ready:
                events = [ev for stamp, ev in self._events if 0 <= now - stamp <= ACTION_TTL]
            self._events.clear()
            return events

    def close(self):
        self._done.set()
        self._offline('手柄已停用')
        if self._worker and self._worker is not threading.current_thread():
            self._worker.join(timeout=.08)
        return self._worker is None or not self._worker.is_alive()
