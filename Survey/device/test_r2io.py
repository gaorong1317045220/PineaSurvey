"""Offline tests for the R2 gate. No device imports, waits, sockets or real threads.

Load a private instance of the module per test. Its imports see only simulated
pins, handle, UART, clock and scheduling. Do not patch process-wide modules:
the same tests can run while unrelated Python threads are active.
"""
import builtins
from pathlib import Path
import threading
from types import ModuleType, SimpleNamespace
import unittest
from unittest.mock import Mock


class _Clock:
    def __init__(self):
        self.t = 100.
        self.on_sleep = None

    def monotonic(self):
        return self.t

    def sleep(self, dt):
        self.t += dt
        if self.on_sleep:
            self.on_sleep()


class _Task:
    def __init__(self, target):
        self.target = target
        self.started = self.cancelled = self.joined = False
        self.fail = False

    def start(self):
        if self.fail:
            raise RuntimeError('simulated resource exhaustion')
        self.started = True

    def cancel(self):
        self.cancelled = True

    def join(self, timeout=None):
        if not self.started:
            raise RuntimeError('cannot join before start')
        self.joined = True

    def is_alive(self):
        return self.started and not (self.cancelled or self.joined)


class _Scheduler:
    Event, Lock, RLock = staticmethod(threading.Event), staticmethod(threading.Lock), staticmethod(threading.RLock)
    current_thread = staticmethod(threading.current_thread)

    def __init__(self):
        self.timers, self.threads = [], []
        self.timer_fail = False
        self.thread_fail = False

    def Thread(self, target, **opts):
        task = _Task(target)
        task.fail = self.thread_fail
        self.threads.append(task)
        return task

    def Timer(self, interval, function):
        task = _Task(function)
        task.fail = self.timer_fail
        self.timers.append(task)
        return task


class _Pin:
    def __init__(self, value=0):
        self.level = value
        self.history = []
        self.read_error = False
        self.stuck = None

    def value(self, value=None):
        if value is not None:
            self.history.append(value)
            self.level = value
        elif self.read_error:
            raise OSError('simulated GPIO failure')
        return self.level if self.stuck is None else self.stuck


class _Input:
    def __init__(self):
        self.online = self.ready = True
        self.started = self.closed = False
        self.pending = []

    def start(self):
        self.started = True

    def close(self):
        self.closed = True
        self.online = False
        return True

    def snapshot(self):
        return dict(online=self.online, ready=self.ready, error='',
                    keys=[], soc=62, alert=False, volts=3.8, age=.002)

    def events(self):
        prev, self.pending = self.pending, []
        return prev


class _UART:
    """Shape of the installed reader's startup, watchdog and stop methods."""
    def __init__(self, dev, **options):
        self.dev = dev
        self.expired = False
        self.commands, self.samples, self.replies = [], [], {}
        self.starts = self.stops = 0
        self.opened = False
        self.on_stop = None

    def _send_wait_ok(self, cmd, timeout_s=2.5):
        self.commands.append(cmd)
        return self.replies.get(cmd, b'OK\r\n')

    def _write_cmd(self, cmd, wait_s=0):
        self.commands.append(cmd)

    def _emit(self, *args, **kwargs):
        self.samples.append(args)

    def _loop(self):
        # The stock UART driver can simply break on a read error.
        return

    def start(self):
        self.starts += 1
        self.opened = True
        for cmd in ('iHALT','iSET:7,20','iLD:1'):
            self._send_wait_ok(cmd)
        self._write_cmd('iFACM', 0.)

    def stop(self):
        self.stops += 1
        if self.on_stop:
            self.on_stop()
        ack = {}
        if self.opened:
            for cmd in ('iHALT', 'iLD:0'):
                ack[cmd] = b'OK' in self._send_wait_ok(cmd)
        self.opened = False
        return ack


class Gate(unittest.TestCase):
    def setUp(self):
        self.clock, self.scheduler = _Clock(), _Scheduler()
        self.pin, self.det = _Pin(), _Pin(0)
        self.pins = {'B18':self.pin, 'B19':self.det}
        self.muxes = []
        self.bad_pin = None
        def mux(pin, fn):
            self.muxes.append((pin, fn))
            return int(pin == self.bad_pin)
        gpio = SimpleNamespace(GPIO=lambda pin,*args,**kw: self.pins[pin],
            Mode=SimpleNamespace(OUT=1,IN=0), Pull=SimpleNamespace(PULL_DOWN=0,PULL_UP=1))
        def current(pin):
            return next((fn for name,fn in reversed(self.muxes) if name==pin),None)
        fake_maix = SimpleNamespace(gpio=gpio, pinmap=SimpleNamespace(set_pin_function=mux,get_pin_function=current),
                                    err=SimpleNamespace(Err=SimpleNamespace(ERR_NONE=0)))
        overrides = dict(time=self.clock, threading=self.scheduler, maix=fake_maix,
                         handle69=SimpleNamespace(Handle=_Input))
        self.imports = overrides
        def fake_import(name, *args, **kwargs):
            if name in overrides:
                return overrides[name]
            if name not in ('math', 're'):
                raise AssertionError('unexpected import: '+name)
            return builtins.__import__(name, *args, **kwargs)
        src = Path(__file__).with_name('r2io.py')
        self.module = ModuleType('test_private_r2io')
        self.module.__builtins__ = dict(vars(builtins), __import__=fake_import)
        exec(compile(src.read_bytes(),str(src),'exec'),self.module.__dict__)
        self.driver = self.module.checked_laser(_UART)
        self.board = self.module.Board()
        self.addCleanup(self.board.close)

    def ready(self):
        self.board.open()
        self.assertTrue(self.board.start_keys())
        self.assertTrue(self.board.check())
        self.clock.t += .31
        self.assertFalse(self.board.check())

    def make(self):
        return self.driver(self.board, dev='/dev/ttyS2', baud=38400, mode='fast', rate_hz=20)

    def start(self):
        self.ready()
        laser = self.make()
        laser.start_confirmed(self.clock.t+70)
        self.assertTrue(self.board.alive())
        self.assertTrue(self.pin.level)
        self.assertEqual(laser.commands[-1],'iFACM')
        self.assertEqual(self.muxes[-2:],[('B0','UART2_TX'),('B1','UART2_RX')])
        self.assertEqual(len(self.scheduler.threads),1)
        return laser

    def tick(self, laser):
        # No OS scheduling. Run one iteration, then signal end of guard.
        event = Mock()
        event.wait.side_effect = [False,True]
        event.is_set.return_value = False
        original = laser._finish69
        laser._finish69 = event
        try:
            self.scheduler.threads[0].target()
        finally:
            laser._finish69 = original

    def test_default_off_and_release(self):
        self.ready()
        self.assertEqual(self.muxes[:4],[('B18','GPIOB18'),('B19','GPIOB19'),
                                         ('A8','I2C7_SCL'),('A9','I2C7_SDA')])
        self.assertTrue(self.pin.history)
        self.assertNotIn(1,self.pin.history)
        self.assertFalse(self.det.history)
        self.assertTrue(self.board.io.started)
        self.assertTrue(self.board.snapshot()['low'])
        self.board.close()
        self.assertTrue(self.board.io.closed)
        self.assertFalse(self.pin.level)

    def test_pinmux_init_failure_is_inert(self):
        self.bad_pin = 'A9'
        self.board.open()
        self.assertFalse(self.board.start_keys())
        self.assertFalse(self.board.io.started)
        self.assertTrue(self.board.check())
        with self.assertRaises((OSError, RuntimeError)):
            self.board.power_for_confirmed_start()
        self.assertNotIn(1,self.pin.history)

    def test_camera_first_and_reset(self):
        self.board.open()
        self.assertEqual(self.muxes,[('B18','GPIOB18'),('B19','GPIOB19')])
        self.assertFalse(self.board.io.started)
        self.assertTrue(self.board.check())
        self.muxes.extend([('A8','camera'),('A9','camera')])
        self.assertTrue(self.board.start_keys())
        self.assertEqual(self.muxes[-2:],[('A8','I2C7_SCL'),('A9','I2C7_SDA')])
        self.assertTrue(self.board.check())
        self.clock.t += .31
        self.assertFalse(self.board.check())
        first=self.board.io
        first.pending=[('MEAS','long')]
        self.assertTrue(self.board.start_keys())
        self.assertTrue(first.closed)
        self.assertIsNot(first,self.board.io)
        self.assertFalse(self.board.events())
        self.assertTrue(self.board.check())
        self.assertNotIn(1,self.pin.history)

    def test_bad_readback_keeps_gate_closed(self):
        self.board.open()
        read=self.board.pinmap.get_pin_function
        self.board.pinmap.get_pin_function=lambda p: 'GPIOA9' if p=='A9' else read(p)
        self.assertFalse(self.board.start_keys())
        self.assertFalse(self.board.io.started)
        self.assertTrue(self.board.check())
        self.assertNotIn(1,self.pin.history)

    def test_retest_refuses_active_or_stalled_reader(self):
        self.ready()
        old=self.board.io
        old.close=Mock(return_value=False)
        self.board.active=True
        self.assertFalse(self.board.start_keys())
        old.close.assert_not_called()
        self.board.active=False
        self.assertFalse(self.board.start_keys())
        self.assertIs(self.board.io,old)
        self.assertTrue(self.board.check())
        self.assertNotIn(1,self.pin.history)

    def test_wrong_device_and_unconfirmed_start(self):
        self.ready()
        for dev in ('/dev/ttyS3','/dev/ttyS1','/dev/ttyS4',None,''):
            with self.assertRaises(ValueError):
                self.driver(self.board, dev=dev)
        with self.assertRaises(ValueError):
            self.driver(self.board)
        laser = self.make()
        with self.assertRaises(RuntimeError):
            laser.start()
        with self.assertRaises((TimeoutError,ValueError)):
            laser.start_confirmed(self.clock.t)
        self.assertEqual(laser.starts,0)
        self.assertNotIn(1,self.pin.history)

    def test_changed_port_before_start(self):
        self.ready()
        laser = self.make()
        laser.dev = '/dev/ttyS3'
        with self.assertRaises(ValueError):
            laser.start_confirmed(self.clock.t+70)
        self.assertNotIn(1,self.pin.history)
        self.assertFalse(laser.starts)

    def test_invalid_deadline(self):
        self.ready()
        for value in (float('nan'),float('inf'),self.clock.t-.01):
            laser = self.make()
            with self.assertRaises(TimeoutError):
                laser.start_confirmed(value)
            self.assertFalse(laser.starts)
        self.assertNotIn(1,self.pin.history)

    def test_deadline_while_power_settles(self):
        self.ready()
        laser = self.make()
        with self.assertRaises(OSError):
            laser.start_confirmed(self.clock.t+.1)
        self.assertFalse(laser.starts)
        self.assertFalse(self.pin.level)
        self.assertTrue(self.scheduler.threads[0].joined)

    def test_no_ghost_key_at_attach_or_detach(self):
        self.board.open()
        self.assertTrue(self.board.start_keys())
        queue = self.board.io
        queue.pending = [('MEAS','long')]
        self.assertFalse(self.board.events())
        self.clock.t += .3
        self.assertFalse(self.board.events())
        queue.pending = [('OK','short')]
        self.assertEqual(self.board.events(), [('OK','short')])
        self.det.level = 1
        queue.pending = [('MEAS','long')]
        self.assertFalse(self.board.events())
        self.det.level = 0
        self.assertTrue(self.board.check())
        self.clock.t += .3
        self.assertFalse(self.board.events())
        queue.ready = False
        self.assertTrue(self.board.check())

    def test_uart_mux_fails_before_enable(self):
        self.ready()
        self.bad_pin = 'B1'
        laser = self.make()
        with self.assertRaises((RuntimeError,OSError)):
            laser.start_confirmed(self.clock.t+70)
        self.assertFalse(laser.starts)
        self.assertNotIn(1,self.pin.history)

    def test_confirmation_rechecks_idle_pin_after_boot(self):
        self.ready()
        self.pin.level = 1
        laser = self.make()
        with self.assertRaises(RuntimeError):
            laser.start_confirmed(self.clock.t+70)
        self.assertFalse(self.pin.level)
        self.assertFalse(laser.starts)
        self.assertNotIn(1,self.pin.history)

    def test_drop_during_settling(self):
        self.ready()
        self.clock.on_sleep = lambda:setattr(self.det,'level',1)
        laser = self.make()
        with self.assertRaises((RuntimeError,OSError)):
            laser.start_confirmed(self.clock.t+70)
        self.assertFalse(self.pin.level)
        self.assertFalse(laser.starts)
        laser.stop()

    def test_no_ack_aborts_initialization(self):
        self.ready()
        laser = self.make()
        laser.replies['iSET:7,20'] = b'ERROR\r\n'
        with self.assertRaises((RuntimeError,OSError)):
            laser.start_confirmed(self.clock.t+70)
        self.assertFalse(self.pin.level)
        self.assertNotIn('iLD:1',laser.commands)
        self.assertNotIn('iFACM',laser.commands)
        self.assertFalse(laser.opened)
        self.assertTrue(laser.expired)
        self.assertTrue(self.scheduler.threads[0].joined)
        laser.stop()
        self.assertEqual(laser.stops,1)

    def test_partial_or_negative_ack_cannot_start(self):
        self.ready()
        laser = self.make()
        laser.replies['iSET:7,20'] = b'NOT OK\r\n'
        with self.assertRaises(TimeoutError):
            laser.start_confirmed(self.clock.t+70)
        self.assertNotIn('iLD:1',laser.commands)
        self.assertNotIn('iFACM',laser.commands)
        self.assertFalse(laser.opened)
        self.assertFalse(self.pin.level)

    def test_stop_acknowledgements_must_be_positive_lines(self):
        laser = self.start()
        laser.replies.update({'iHALT':b'STOP\r\nOK\r\n','iLD:0':b'NOT OK\r\n'})
        laser.ack = {}
        ack = laser.stop()
        self.assertTrue(ack['iHALT'])
        self.assertFalse(ack['iLD:0'])
        self.assertFalse(laser.ack['iLD:0'])
        self.assertTrue(ack['L_ON_low'])

    def test_stock_guarded_laser_wrapper_with_fake_uart(self):
        # Exercise the real inherited ack cache while all I/O remains stubbed.
        self.imports.update(os=None, stat=None, json=None,
            pathlib=SimpleNamespace(Path=None), l1_laser=SimpleNamespace(L1LaserReader=_UART))
        src = Path(__file__).with_name('p63_device.py')
        parent = ModuleType('test_private_device')
        parent.__builtins__ = self.module.__builtins__
        exec(compile(src.read_bytes(),str(src),'exec'),parent.__dict__)
        self.driver = self.module.checked_laser(parent.GuardedLaser)
        laser = self.start()
        laser.replies['iLD:0'] = b'NOK\r\n'
        self.assertEqual(laser.stop(), {'iHALT':True, 'iLD:0':False, 'L_ON_low':True})
        self.assertTrue(laser.done.is_set())
        self.assertFalse(laser.opened)
        self.assertFalse(self.pin.level)

    def test_failed_reader_thread_still_releases_uart(self):
        class Reader(_UART):
            def start(self):
                super().start()
                self._thread = SimpleNamespace(ident=None)
                raise RuntimeError('reader thread unavailable')

            def stop(self):
                if self._thread is not None:
                    raise RuntimeError('cannot join unstarted reader')
                return super().stop()

        self.ready()
        laser = self.module.checked_laser(Reader)(self.board,dev=self.module.PORT)
        with self.assertRaises(RuntimeError):
            laser.start_confirmed(self.clock.t+70)
        self.assertTrue(laser.expired)
        self.assertFalse(self.pin.level)
        self.assertFalse(laser.opened)
        self.assertTrue(self.scheduler.threads[0].joined)

    def test_release_after_timer_creation_failure(self):
        laser = self.start()
        self.scheduler.timer_fail = True
        laser.on_stop = lambda:self.assertFalse(self.pin.level)
        self.assertTrue(laser.stop()['L_ON_low'])
        self.assertFalse(laser.opened)
        self.assertTrue(self.scheduler.threads[0].joined)

    def test_no_uart_without_guard(self):
        self.ready()
        self.scheduler.thread_fail = True
        laser = self.make()
        with self.assertRaises(RuntimeError):
            laser.start_confirmed(self.clock.t+70)
        self.assertFalse(laser.starts)
        self.assertFalse(self.pin.level)
        self.assertTrue(laser.expired)

    def test_guard_exception_trips(self):
        laser = self.start()
        self.board.alive = Mock(side_effect=OSError('simulated link error'))
        self.tick(laser)
        self.assertTrue(laser.expired)
        self.assertFalse(self.pin.level)
        self.assertTrue(self.board.snapshot()['reason'])
        laser.stop()

    def test_uart_reader_exits_trips_immediately(self):
        laser = self.start()
        laser._loop()
        self.assertTrue(laser.expired)
        self.assertFalse(self.pin.level)
        self.assertIn('串口',self.board.snapshot()['reason'])
        laser.stop()

    def test_stop_during_start_prevents_serial_commands(self):
        self.ready()
        laser = self.make()
        self.clock.on_sleep = laser.stop
        with self.assertRaises(OSError):
            laser.start_confirmed(self.clock.t+70)
        self.assertFalse(laser.starts)
        self.assertFalse(self.pin.level)
        self.assertTrue(laser.expired)
        self.assertTrue(self.scheduler.threads[0].joined)

    def test_single_use_including_during_operation(self):
        laser = self.start()
        with self.assertRaises(RuntimeError):
            laser.start_confirmed(self.clock.t+70)
        self.assertTrue(self.board.alive())
        laser.stop()
        with self.assertRaises(RuntimeError):
            laser.start_confirmed(self.clock.t+70)
        self.assertFalse(self.pin.level)
        self.assertEqual(self.pin.history.count(1),1)
        self.assertEqual(laser.starts,1)

    def test_stop_before_start_invalidates_reader(self):
        self.ready()
        laser = self.make()
        laser.stop()
        with self.assertRaises(RuntimeError):
            laser.start_confirmed(self.clock.t+70)
        self.assertNotIn(1,self.pin.history)

    def test_snapshot_catches_transient_disconnect(self):
        laser = self.start()
        self.det.level = 1
        data = self.board.snapshot()
        self.assertFalse(data['active'])
        self.assertTrue(data['low'])
        self.assertFalse(self.pin.level)
        self.det.level = 0
        self.assertTrue(self.board.check())
        self.tick(laser)
        self.assertTrue(laser.expired)
        self.clock.t += .32
        self.assertFalse(self.board.check())
        self.assertFalse(self.board.alive())
        laser.stop()

    def test_disconnect_does_not_autorestart(self):
        laser = self.start()
        laser._emit(123,500,1,0)
        self.det.level = 1
        self.tick(laser)
        self.assertTrue(laser.expired)
        self.assertFalse(self.pin.level)
        self.det.level = 0
        self.clock.t += 8
        laser._emit(213,501,1,0)
        self.assertEqual(len(laser.samples),1)
        self.assertEqual(laser._maybe_watchdog_recover(self.clock.t,2,3,'silence',None,None),3)
        self.assertEqual(laser.commands.count('iFACM'),1)
        self.assertFalse(self.board.alive())
        laser.stop()
        self.assertEqual(self.pin.history.count(1),1)

    def test_i2c_offline_or_stale_trips(self):
        laser = self.start()
        self.board.io.online = False
        self.tick(laser)
        self.assertTrue(laser.expired)
        self.assertFalse(self.pin.level)
        self.board.io.online = True
        self.assertFalse(self.board.alive())
        self.assertEqual(self.pin.history.count(1),1)
        laser.stop()

    def test_bad_readback_never_reports_verified_low(self):
        laser = self.start()
        self.pin.read_error = True
        self.tick(laser)
        self.assertFalse(self.pin.level)
        self.assertTrue(laser.expired)
        self.assertFalse(laser.stop()['L_ON_low'])

    def test_no_valid_distance(self):
        laser = self.start()
        self.clock.t += 5.1
        laser.heartbeat = self.clock.t
        self.tick(laser)
        self.assertTrue(laser.expired)
        self.assertFalse(self.pin.level)
        laser.stop()

    def test_deadline_with_healthy_heartbeat(self):
        laser = self.start()
        self.clock.t = laser.deadline
        laser.heartbeat = self.clock.t
        laser._emit(500,800,1,0)
        self.tick(laser)
        self.assertTrue(laser.expired)
        self.assertFalse(self.pin.level)
        laser.stop()

    def test_no_heartbeat(self):
        laser = self.start()
        self.clock.t += 3.7
        laser._emit(123,500,1,0)
        self.tick(laser)
        self.assertTrue(laser.expired)
        self.assertFalse(self.pin.level)
        laser.stop()

    def test_power_cut_when_uart_stop_stalls(self):
        laser = self.start()
        def stall():
            self.scheduler.timers[0].target()
            self.assertFalse(self.pin.level)
        laser.on_stop = stall
        self.assertTrue(laser.stop()['L_ON_low'])
        self.assertFalse(self.pin.level)

    def test_stop_always_cuts_power_even_if_uart_raises(self):
        laser = self.start()
        laser.on_stop = Mock(side_effect=OSError('UART'))
        try:
            laser.stop()
        except OSError:
            pass
        self.assertFalse(self.pin.level)
        self.assertTrue(laser._finish69.is_set())
        self.assertFalse(self.scheduler.timers[0].is_alive())

    def test_idempotent_stop_cancels_guard_and_timer(self):
        laser = self.start()
        ack = laser.stop()
        self.assertEqual(laser.commands[-2:],['iHALT','iLD:0'])
        self.assertTrue(ack['iHALT'] and ack['iLD:0'] and ack['L_ON_low'])
        self.assertEqual(ack,laser.stop())
        self.assertEqual(laser.stops,1)
        self.assertFalse(self.pin.level)
        self.assertTrue(laser._finish69.is_set())
        timer = self.scheduler.timers[0]
        self.assertTrue(timer.cancelled and timer.joined)
        self.assertTrue(self.scheduler.threads[0].joined)
        laser._emit(123,500,1,0)
        self.assertFalse(laser.samples)


if __name__ == '__main__':
    unittest.main()
