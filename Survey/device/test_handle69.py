"""Offline device stubs only. No real /dev file, GPIO or network access."""
import threading
import time
import unittest
from unittest.mock import Mock, patch

import handle69 as hw


class RegisterTests(unittest.TestCase):
    def test_combined_reads_only(self):
        # Exercise the actual ctypes structures, including big-endian VCELL.
        operations = []
        values = {(0x20, 0): 0xbe, (0x20, 2): 0, (0x20, 3): 255,
                  (0x36, 2): 0xc000, (0x36, 4): 0x5380}
        def fake(fd, cmd, arg, *args):
            self.assertEqual(fd, 90)
            if cmd == hw.I2C_SLAVE:
                self.assertIn(arg, [0x20, 0x36])
                return 0
            self.assertEqual(cmd, hw.I2C_RDWR)
            self.assertEqual(arg.nmsgs, 2)
            tx, rx = arg.msgs[0], arg.msgs[1]
            self.assertEqual((tx.length, tx.flags, rx.flags), (1, 0, 1))
            self.assertEqual(tx.addr, rx.addr)
            self.assertEqual(rx.length, 1 if tx.addr == 0x20 else 2)
            key = tx.addr, tx.buf[0]
            operations.append(key)
            for i,v in enumerate(values[key].to_bytes(rx.length, 'big')):
                rx.buf[i] = v
            return 2
        bus = hw._Bus.__new__(hw._Bus)
        bus.fd, bus._address, bus._ioctl = 90, None, fake
        self.assertEqual(hw._read_keys(bus), 0xbe)
        self.assertEqual(hw._read_battery(bus), (84, 3.84))
        self.assertEqual(operations, [(32,3), (32,2), (32,0), (54,2), (54,4)])
        for pair in ((32,1), (54,6), (30,2)):
            with self.assertRaises(ValueError):
                bus.read(*pair)
        bus._ioctl = Mock(return_value=1)
        with self.assertRaises(OSError):
            bus.read(0x20,0)

    def test_bad_direction_or_polarity(self):
        for conf, polarity in ((0x8f,0), (0xbf,0), (0xff,1)):
            bus = Mock()
            bus.read.side_effect = [conf, polarity]
            with self.assertRaises(ValueError):
                hw._read_keys(bus)
            bus.write.assert_not_called()

    def test_invalid_gauge(self):
        for value in ([0, 10], [0xffff, 0], [0xc000, 0xffff]):
            bus = Mock()
            bus.read.side_effect = value
            with self.assertRaises(ValueError):
                hw._read_battery(bus)
        bus = Mock()
        bus.read.side_effect = [0xc000, 0]
        self.assertEqual(hw._read_battery(bus), (0, 3.84))


class Inputs(unittest.TestCase):
    def setUp(self):
        self.now = 0.
        timer = patch.object(hw, 'time')
        self.addCleanup(timer.stop)
        timer.start().monotonic.side_effect = lambda: self.now
        self.h = hw.Handle()
        self.addCleanup(self.h.close)

    def feed(self, mask, steps):
        for _ in range(steps):
            self.now += .02
            self.h._sample(0xbf ^ mask, self.now)

    def test_all_short(self):
        self.assertIsNone(self.h.snapshot()['age'])
        self.feed(0, 10)
        self.assertTrue(self.h.snapshot()['ready'])
        for i,key in enumerate(['MEAS','OK','NEXT','PREV','UP','DOWN']):
            self.feed(1<<i, 5)
            self.assertEqual(self.h.snapshot()['keys'], [key])
            self.assertEqual(self.h.events(), [])
            self.feed(0, 5)
            self.assertEqual(self.h.events(), [(key,'short')])
            self.assertEqual(self.h.events(), [])

    def test_held_key_at_boot(self):
        self.feed(1, 150)
        self.assertEqual(self.h.snapshot()['keys'], ['MEAS'])
        self.assertFalse(self.h.snapshot()['ready'])
        self.feed(0, 10)
        self.assertEqual(self.h.events(), [])
        self.assertTrue(self.h.snapshot()['ready'])

    def test_single_long_only(self):
        self.feed(0, 12)
        self.feed(1, 47)
        self.assertEqual(self.h.events(), [])
        self.feed(1, 4)
        self.assertEqual(self.h.events(), [('MEAS','long')])
        self.feed(1, 100)
        self.feed(0, 8)
        self.assertEqual(self.h.events(), [])

    def test_bounce_and_chords(self):
        self.feed(0, 10)
        self.feed(1, 1)
        self.feed(0, 4)
        self.assertEqual(self.h.events(), [])
        for mask in (3,2):
            self.feed(1, 4)
            self.feed(mask, 5)
            self.assertFalse(self.h.snapshot()['ready'])
            self.feed(2, 60)
            self.feed(0, 10)
            self.assertEqual(self.h.events(), [])
        self.feed(1, 6)
        self.feed(0, 1)
        self.feed(1, 4)
        self.feed(0, 4)
        self.assertEqual(self.h.events(), [('MEAS','short')])

    def test_syswake_and_alert_are_not_keys(self):
        self.feed(0, 10)
        self.feed(0xc0, 55)
        self.assertTrue(self.h.snapshot()['alert'])
        self.assertEqual(self.h.snapshot()['keys'], [])
        self.feed(0, 5)
        self.assertFalse(self.h.snapshot()['alert'])
        self.assertEqual(self.h.events(), [])

    def test_unplug_and_rearm(self):
        self.feed(0, 10)
        self.feed(2, 16)
        self.h._offline('断开')
        self.assertFalse(self.h.snapshot()['online'])
        self.feed(2, 64)
        self.feed(0, 10)
        self.assertEqual(self.h.events(), [])
        self.feed(2, 4)
        self.feed(0, 4)
        self.assertEqual(self.h.events(), [('OK','short')])

    def test_pause_invalidates_active_and_queued_input(self):
        self.feed(0, 10)
        self.feed(2, 50)
        self.now += .20
        for name in ('raw','alert','volts','soc'):
            self.assertIsNone(self.h.snapshot()[name])
        self.assertFalse(self.h.snapshot()['online'])
        self.assertEqual(self.h.events(), [])
        self.feed(2, 12)
        self.feed(0, 11)
        self.assertEqual(self.h.events(), [])
        self.feed(1, 4)
        self.feed(0, 20)
        self.assertEqual(self.h.events(), [])


class Worker(unittest.TestCase):
    def test_never_touches_unprepared_bus(self):
        with patch.object(hw, '_Bus') as constructor:
            for callback in (lambda:False, Mock(side_effect=OSError())):
                h = hw.Handle(callback)
                h.start()
                h._worker.join(1)
                self.assertFalse(h.snapshot()['online'])
                self.assertFalse(h._worker.is_alive())
                h.close()
            constructor.assert_not_called()

    def test_worker_does_not_hold_ui_lock_during_io(self):
        entered, release = threading.Event(), threading.Event()
        def wait_read(address, reg):
            entered.set()
            release.wait(2.)
            return 0
        with patch.object(hw, '_Bus') as constructor:
            constructor.return_value.read.side_effect = wait_read
            h = hw.Handle()
            try:
                h.start()
                h.start()
                self.assertTrue(entered.wait(1))
                self.assertIsNone(h.snapshot()['age'])
                self.assertEqual(h.events(), [])
                h.close()
                self.assertFalse(h.snapshot()['online'])
                constructor.assert_called_once()
            finally:
                release.set()
                h._worker.join(1)
                h.close()
            constructor.return_value.close.assert_called_once()

    def test_missing_gauge_does_not_drop_keys(self):
        def read(address, reg):
            if address == hw.GAUGE:
                raise OSError('NACK')
            return {0:0xbf, 2:0, 3:0xff}[reg]
        with patch.object(hw, '_Bus') as constructor:
            constructor.return_value.read.side_effect = read
            h = hw.Handle()
            try:
                h.start()
                end = time.monotonic()+2.
                while time.monotonic() < end:
                    if any(args.args[0]==hw.GAUGE for args in list(constructor.return_value.read.call_args_list)):
                        break
                    time.sleep(.02)
                else:
                    self.fail('gauge was not polled')
                sample = h.snapshot()
                self.assertTrue(sample['ready'])
                self.assertIsNone(sample['soc'])
                self.assertIsNone(sample['volts'])
            finally:
                h.close()


if __name__ == '__main__':
    unittest.main()
