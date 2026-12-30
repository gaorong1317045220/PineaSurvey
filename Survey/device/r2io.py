"""Only the RM01 V3 R2 PMOD connection. Never probe another UART or pulse SYS_WAKE."""
import math
import threading
import time
from handle69 import Handle

PORT='/dev/ttyS2'

class Board:
    def __init__(self):
        self.lock=threading.RLock()
        self.enable=self.detect=None
        self.low_ok=False
        self.active=False
        self.hardware_error='等待初始化'
        self.gpio_ready=False
        self.keys_started=False
        self.since=None
        self.io=Handle()
        self.now=time.monotonic
        self._reason=''
    def mux(self,pin,fn):
        if self.pinmap.set_pin_function(pin,fn)!=self.err.Err.ERR_NONE:
            raise OSError('pinmap '+pin+' '+fn)
    def open(self):
        try:
            from maix import gpio,pinmap,err
            self.pinmap,self.err=pinmap,err
            # The R2 head has an external pull-down at L_ON. Never take over
            # a port unless it can be initialized to the inactive level.
            self.mux('B18','GPIOB18')
            self.enable=gpio.GPIO('B18',gpio.Mode.OUT,gpio.Pull.PULL_DOWN)
            if not self.off():raise OSError('L_ON')
            self.mux('B19','GPIOB19')
            self.detect=gpio.GPIO('B19',gpio.Mode.IN,gpio.Pull.PULL_UP)
            self.gpio_ready=True
            self.hardware_error='等待相机就绪'
        except Exception:
            self.off()
            self.hardware_error='检查 PMOD 引脚复用'

    def start_keys(self):
        """Run after the sensor warm-up, or on an explicit idle self-test reset.

        The camera startup on RM01 can overwrite A8/A9. Never touch UART,
        re-arm the laser, or start a second reader over a pending I2C read.
        """
        with self.lock:
            if self.active or not self.gpio_ready:
                return False
            self.since=None
            self.hardware_error='正在检查手柄'
            if not self.off():
                self.hardware_error='请检查激光关断控制'
                return False
            if self.keys_started:
                if not self.io.close():
                    self.hardware_error='按键仍忙，请稍后重测'
                    return False
                self.io=Handle()
                self.keys_started=False
            try:
                for pin,func in [('B18','GPIOB18'),('B19','GPIOB19')]:
                    if self.pinmap.get_pin_function(pin)!=func:
                        raise OSError('PMOD GPIO mismatch')
                pair=(('A8','I2C7_SCL'),('A9','I2C7_SDA'))
                for pin,func in pair:
                    self.mux(pin,func)
                for pin,func in pair:
                    if self.pinmap.get_pin_function(pin)!=func:
                        raise OSError('I2C7 mux readback')
                self.io.start()
                self.keys_started=True
                self.hardware_error=''
                return True
            except Exception:
                self.hardware_error='手柄引脚异常，请点重测'
                return False
    def off(self):
        with self.lock:
            self.active=False
            self.low_ok=False
            try:
                if self.enable is not None:
                    self.enable.value(0)
                    self.low_ok=self.enable.value()==0
            except Exception:
                pass
            return self.low_ok
    def _present(self):
        try:return self.detect is not None and self.detect.value()==0
        except Exception:return False
    def snapshot(self):
        with self.lock:
            data=self.io.snapshot()
            det=self._present()
            now=self.now()
            if not det or not data['online']:
                self.since=None
                if self.active:self.trip('手柄或测距供电中断')
            elif self.since is None:self.since=now
            stable=self.since is not None and now-self.since>=.25
            data.update(det=det,stable=stable,active=self.active,low=self.low_ok,
                        fault=self.hardware_error,reason=self._reason)
            return data
    def events(self):
        events=self.io.events()
        data=self.snapshot()
        return events if data['stable'] and data['ready'] and not data['fault'] else []
    def check(self):
        d=self.snapshot()
        if d['fault']:return d['fault']
        if not d['det']:return '检查手柄 10 针线和 J101 插接'
        if not d['online']:return d['error'] or '手柄按键未连接'
        if not d['ready'] or not d['stable']:return '松开按键，等手柄连接稳定'
        with self.lock:
            if not self.low_ok or self.active:return '请核对激光电源控制'
            # Recheck at the actual confirmation and again after the UART
            # mux, rather than trusting the level observed at application boot.
            try:
                if self.enable.value()==0:return ''
            except Exception:pass
            self.trip('激光电源回读异常')
            return self._reason
    def power_for_confirmed_start(self):
        # Only called after the app's local arm + separate confirmation.
        with self.lock:
            if self.check():raise RuntimeError('R2 not ready')
            self.mux('B0','UART2_TX')
            self.mux('B1','UART2_RX')
            if self.check():raise RuntimeError('R2 link changed')
            self._reason=''
            try:
                self.enable.value(1)
                if self.enable.value()!=1:raise OSError('L_ON high')
                self.active=True
                self.low_ok=False
            except Exception:
                self.off()
                raise
    def alive(self):
        with self.lock:
            if not self.active:return False
            try:
                if self._present() and self.io.snapshot()['online'] and self.enable.value()==1:
                    return True
            except Exception:pass
            self.trip('手柄或测距供电中断')
            return False
    def trip(self,reason):
        with self.lock:
            self._reason=reason
            self.since=None
            self.off()
    def close(self):
        self.off()
        self.io.close()

def checked_laser(base):
    """Add power gating to the installed driver's UART protocol and deadline guard."""
    class DirectLaser(base):
        def __init__(self,board,**kwargs):
            if kwargs.get('dev')!=PORT:raise ValueError('R2 requires UART2')
            super().__init__(**kwargs)
            self.board=board
            self._finish69=threading.Event()
            self._loop_start=None
            self._initializing=False
            self._used69=False
            self._guard69=None
            self._stop_lock69=threading.RLock()
            self._ack69=None

        def _expire(self,reason):
            # Power first. The application observes expired and calls stop()
            # on its own thread to close the UART and collect the stop report.
            try:self.board.trip(reason)
            finally:self.expired=True

        def _guard(self):
            try:
                while not self._finish69.wait(.045):
                    now=time.monotonic()
                    if not self.board.alive():
                        self.expired=True
                        return
                    if (not math.isfinite(self.deadline) or not math.isfinite(self.heartbeat)
                            or now>=self.deadline or now-self.heartbeat>(6.5 if self._initializing else 3.5)):
                        self._expire('测距保护超时')
                        return
                    if self._loop_start is not None:
                        last=max(self._loop_start,float(getattr(self,'last_valid_wall69',0)))
                        if now-last>5.0:
                            self._expire('未收到有效距离')
                            return
            except BaseException:
                self._expire('测距保护异常')

        def _loop(self):
            # The stock reader can silently return on UART errors. Do not
            # leave L_ON asserted while waiting for a missing next sample.
            try:return super()._loop()
            finally:
                if not self._finish69.is_set() and not self.expired:
                    self._expire('测距串口中断')
        def _emit(self,*args,**kwargs):
            if self.expired or self._finish69.is_set():return
            self.last_valid_wall69=time.monotonic()
            return super()._emit(*args,**kwargs)
        def _maybe_watchdog_recover(self,now_s,last_valid_s,last_kick_s,*args,**kwargs):
            # With a mechanical lock, never restart emission after a silence.
            return last_kick_s

        def _require_start(self):
            if (not self._initializing or self.expired or self._finish69.is_set()
                    or self.dev!=PORT or time.monotonic()>=self.deadline or not self.board.alive()):
                raise OSError('R2 laser start interrupted')

        def _send_wait_ok(self,cmd,timeout_s=2.5):
            stopping=self._finish69.is_set() and cmd in ('iHALT','iLD:0')
            if not stopping:self._require_start()
            raw=super()._send_wait_ok(cmd,timeout_s)
            # The installed reader accepts the substring OK. Require a full
            # final line, including when it has already updated its stop ack.
            lines=raw.strip().splitlines() if raw else []
            ok=bool(lines and lines[-1].strip()==b'OK')
            if stopping:
                if hasattr(self,'ack'):self.ack[cmd]=ok
                return raw if ok else b''
            if not ok:raise TimeoutError(cmd)
            return raw

        def _write_cmd(self,cmd,*args,**kwargs):
            self._require_start()
            return super()._write_cmd(cmd,*args,**kwargs)

        def start_confirmed(self,deadline):
            with self._stop_lock69:
                if self._used69 or self.expired or self._finish69.is_set():
                    raise RuntimeError('R2 requires a fresh confirmation and reader')
                self._used69=True
                if self.dev!=PORT:raise ValueError('R2 requires UART2')
                self.deadline=deadline
                self.heartbeat=time.monotonic()
                if not math.isfinite(deadline) or self.heartbeat>=deadline:
                    raise TimeoutError('end of recording')
                self._initializing=True
                try:
                    self.board.power_for_confirmed_start()
                    guard=threading.Thread(target=self._guard,daemon=True)
                    guard.start()
                    self._guard69=guard
                    # Match the settled power-up interval of the proven momentary test.
                    time.sleep(.75)
                    self._require_start()
                    super().start()
                    self._require_start()
                    self._loop_start=self.heartbeat=time.monotonic()
                except BaseException:
                    self._expire('测距启动失败，请检查使用档和 J103')
                    try:self.stop()
                    except Exception:pass
                    raise
                finally:self._initializing=False

        def start(self):
            raise RuntimeError('local confirmation required')

        def stop(self):
            if self._initializing:
                # Abort a pending start even when the serial driver is still
                # waiting for a response under the lifecycle lock.
                self._finish69.set()
                self.board.off()
            with self._stop_lock69:
                if self._ack69 is not None:return dict(self._ack69)
                # Try the two UART stop commands. Bound the powered interval
                # independently in case UART or reader shutdown stalls.
                self._finish69.set()
                timer=None
                ack={}
                try:
                    try:
                        cutoff=threading.Timer(3.35,self.board.off)
                        cutoff.daemon=True
                        cutoff.start()
                        timer=cutoff
                    except Exception:
                        # Never rely on starting a new thread to turn off.
                        self.board.off()
                    # Reader.start creates its thread before calling start().
                    # If thread creation failed, the base join would otherwise
                    # throw before closing the already opened serial port.
                    worker=getattr(self,'_thread',None)
                    if worker is not None and worker.ident is None:self._thread=None
                    ack=super().stop() or {}
                finally:
                    ack['L_ON_low']=self.board.off()
                    self._ack69=ack
                    if timer is not None:
                        timer.cancel()
                        timer.join(timeout=.1)
                    if self._guard69 is not None and self._guard69 is not threading.current_thread():
                        self._guard69.join(timeout=.15)
                return dict(ack)
    return DirectLaser

