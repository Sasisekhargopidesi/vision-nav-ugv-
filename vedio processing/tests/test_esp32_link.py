"""Tests for control/transport.py and control/esp32_link.py. No hardware: an in-memory USB cable,
a virtual clock, and pyserial's loop:// device for the real-pyserial code path.
"""
import time
import unittest

from control import protocol as p
from control.esp32_link import Esp32Link, SPD_GO, SPD_STOP
from control.transport import SerialTransport, TransportError, VirtualUsb, serial_factory


class Clock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t

    def advance(self, dt):
        self.t += dt


def tel(ms=0, yaw=0, state="IDLE", **kw):
    base = dict(ms=ms, state=state, yaw=yaw, rate=0, odo=0, speed=0, front=-1, left=-1, right=-1,
                back=-1, aux=-1, veto=0)
    base.update(kw)
    return p.Telemetry(**base)


def device_lines(usb):
    """Everything the (fake) ESP32 has received so far, decoded."""
    framer = p.LineFramer()
    return [p.decode_line(x) for x in framer.feed(usb.device.read())]


def make(usb=None, **kw):
    usb = usb or VirtualUsb()
    clock = Clock()
    link = Esp32Link(usb.connect, clock=clock, **kw)
    return usb, clock, link


class ConnectAndSendTests(unittest.TestCase):
    def test_connects_on_first_poll(self):
        usb, clock, link = make()
        self.assertFalse(link.connected)
        link.poll()
        self.assertTrue(link.connected)
        self.assertEqual((link.epoch, link.stats.connects), (1, 1))

    def test_commands_reach_the_device_with_rising_sequence_numbers(self):
        usb, clock, link = make()
        link.poll()
        self.assertTrue(link.arm())
        self.assertTrue(link.drive(450, SPD_GO, 400))
        self.assertTrue(link.drive_deg(-12.34, go=False, ttl_ms=300))
        self.assertTrue(link.manual("L"))
        self.assertTrue(link.stop())
        self.assertTrue(link.disarm())
        self.assertEqual(device_lines(usb), [
            p.Arm(), p.Drive(0, 450, SPD_GO, 400), p.Drive(1, -123, SPD_STOP, 300),
            p.Manual(2, "L"), p.Stop(), p.Disarm()])

    def test_invalid_command_raises_and_sends_nothing(self):
        usb, clock, link = make()
        link.poll()
        for bad in (lambda: link.drive(0, 1, p.TTL_MAX_MS + 1), lambda: link.drive(0, 101, 400),
                    lambda: link.drive(10**9, 1, 400), lambda: link.manual("X")):
            with self.assertRaises(p.ProtocolError):
                bad()
        self.assertEqual(device_lines(usb), [])
        self.assertEqual(link.stats.tx_msgs, 0)

    def test_send_before_connection_is_dropped_not_queued(self):
        usb, clock, link = make(VirtualUsb(plugged=False))
        link.poll()
        self.assertFalse(link.drive(0, 1, 400))
        self.assertEqual(link.stats.tx_dropped, 1)
        usb.plug()
        clock.advance(1.0)
        link.poll()
        self.assertTrue(link.connected)
        self.assertEqual(device_lines(usb), [])      # nothing was queued for later


class ReceiveTests(unittest.TestCase):
    def test_telemetry_split_across_reads_and_age(self):
        usb, clock, link = make()
        link.poll()
        wire = tel(ms=5, yaw=123).encode()
        usb.device.write(wire[:7])
        link.poll()
        self.assertIsNone(link.latest_telemetry())
        usb.device.write(wire[7:])
        clock.advance(0.05)
        link.poll()
        msg, age = link.latest_telemetry()
        self.assertEqual((msg.yaw, msg.ms), (123, 5))
        self.assertAlmostEqual(age, 0.0)
        clock.advance(0.25)
        self.assertAlmostEqual(link.latest_telemetry()[1], 0.25)

    def test_gps_and_drain(self):
        usb, clock, link = make()
        link.poll()
        usb.device.write(tel(ms=1).encode() + tel(ms=2).encode()
                         + p.Gps(1, 1, 8, 110, 1, 2, 3, 4).encode())
        link.poll()
        self.assertEqual([m.ms for _, m in link.drain_telemetry()], [1, 2])
        self.assertEqual(link.drain_telemetry(), [])
        self.assertEqual(link.latest_gps()[0].sats, 8)
        self.assertEqual(len(link.drain_gps()), 1)

    def test_garbage_is_counted_and_ignored(self):
        usb, clock, link = make()
        link.poll()
        good = tel(ms=9).encode()
        usb.device.write(b"ets Jun  8 2016 00:22:57\nrst:0x1 (POWERON_RESET)\n")     # boot ROM text
        usb.device.write(good.replace(b"T,9", b"T,8"))                              # bad checksum
        usb.device.write(p.frame("T,1,IDLE,0,0,0,0,0,0,0,0,0,200").replace(b"\n", b"\n"))  # bad range
        usb.device.write(b"\x00\xff" * 100 + b"\n")                                  # binary junk
        usb.device.write(p.Arm().encode())                                           # wrong direction
        usb.device.write(good)
        link.poll()
        s = link.stats
        self.assertEqual(link.latest_telemetry()[0].ms, 9)
        # 2 boot-ROM lines = bad_format; the 200-byte junk line is over the length limit = overflow
        self.assertEqual((s.bad_format, s.bad_checksum, s.bad_range, s.unexpected, s.rx_ok),
                         (2, 1, 1, 1, 1))
        self.assertEqual(s.overflows, 1)
        self.assertEqual(len(link.bad_lines), 4)          # 2 boot lines + bad checksum + bad range

    def test_overlong_junk_does_not_break_the_next_message(self):
        usb, clock, link = make()
        link.poll()
        usb.device.write(b"A" * 5000)
        link.poll()
        usb.device.write(b"B" * 300 + b"\n" + tel(ms=4).encode())
        link.poll()
        self.assertEqual(link.latest_telemetry()[0].ms, 4)
        self.assertGreaterEqual(link.stats.overflows, 1)


class ReconnectTests(unittest.TestCase):
    def test_unplug_detected_on_next_poll_and_state_cleared(self):
        usb, clock, link = make()
        link.poll()
        usb.device.write(tel(ms=1).encode())
        link.poll()
        self.assertIsNotNone(link.latest_telemetry())
        usb.unplug()
        link.poll()
        self.assertFalse(link.connected)
        self.assertIsNone(link.latest_telemetry())            # stale session data is discarded
        self.assertEqual(link.stats.disconnects, 1)

    def test_send_fails_while_unplugged_and_is_not_replayed_after_replug(self):
        usb, clock, link = make()
        link.poll()
        usb.unplug()
        self.assertFalse(link.drive(0, SPD_GO, 400))          # write detects the loss itself
        self.assertFalse(link.connected)
        self.assertFalse(link.drive(0, SPD_GO, 400))
        usb.plug()
        clock.advance(5.0)
        link.poll()
        self.assertTrue(link.connected)
        self.assertEqual(device_lines(usb), [])
        self.assertEqual(link.stats.tx_dropped, 2)

    def test_reconnect_backoff_and_epoch(self):
        attempts = []
        usb = VirtualUsb()

        def factory():
            attempts.append(clock.t)
            return usb.connect()

        clock = Clock()
        link = Esp32Link(factory, clock=clock, reconnect_delay=(0.25, 2.0), silence_timeout=None)
        link.poll()
        usb.unplug()
        link.poll()                                           # drop detected at t0
        t0 = clock.t
        del attempts[:]
        for _ in range(160):                                  # 20 s in 0.125 s steps (binary-exact)
            clock.advance(0.125)
            link.poll()
        gaps = [b - a for a, b in zip(attempts, attempts[1:])]
        self.assertEqual(attempts[0] - t0, 0.25)
        self.assertEqual(gaps[:5], [0.5, 1.0, 2.0, 2.0, 2.0])  # doubles, then capped at 2.0
        usb.plug()
        for _ in range(24):
            clock.advance(0.125)
            link.poll()
        self.assertTrue(link.connected)
        self.assertEqual(link.epoch, 2)

    def test_silence_timeout_reopens_the_port(self):
        usb, clock, link = make(silence_timeout=1.0)
        link.poll()
        for _ in range(8):                                    # alive: telemetry every 0.2 s
            clock.advance(0.2)
            usb.device.write(tel().encode())
            link.poll()
        self.assertEqual(link.epoch, 1)
        for _ in range(8):                                    # board hangs: nothing for 1.6 s
            clock.advance(0.2)
            link.poll()
        self.assertEqual(link.stats.disconnects, 1)
        clock.advance(0.5)
        link.poll()
        self.assertEqual(link.epoch, 2)                       # reopened, flagged as a new session

    def test_garbage_does_not_count_as_life(self):
        usb, clock, link = make(silence_timeout=1.0)
        link.poll()
        for _ in range(8):
            clock.advance(0.2)
            usb.device.write(b"noise noise\n")
            link.poll()
        self.assertEqual(link.stats.disconnects, 1)

    def test_link_never_arms_by_itself_after_reconnect(self):
        usb, clock, link = make()
        link.poll()
        link.arm()
        device_lines(usb)
        usb.unplug()
        link.poll()
        usb.plug()
        clock.advance(1.0)
        link.poll()
        self.assertEqual(link.epoch, 2)
        self.assertEqual(device_lines(usb), [])               # no ARM was re-sent


class ThreadTests(unittest.TestCase):
    def test_background_thread_receives_and_close_sends_disarm(self):
        usb = VirtualUsb()
        link = Esp32Link(usb.connect)                         # real clock
        link.start()
        try:
            usb.device.write(tel(ms=77, yaw=5).encode())
            deadline = time.monotonic() + 2.0
            while link.latest_telemetry() is None and time.monotonic() < deadline:
                time.sleep(0.005)
            self.assertEqual(link.latest_telemetry()[0].ms, 77)
            self.assertTrue(link.drive(100, SPD_GO, 400))
        finally:
            link.close()
        got = device_lines(usb)
        self.assertEqual(got[0], p.Drive(0, 100, SPD_GO, 400))
        self.assertEqual(got[-1], p.Disarm())
        self.assertFalse(link.connected)

    def test_thread_survives_unplug_and_reconnects(self):
        usb = VirtualUsb()
        link = Esp32Link(usb.connect, reconnect_delay=(0.02, 0.05))
        link.start()
        try:
            time.sleep(0.05)
            usb.unplug()
            time.sleep(0.15)
            self.assertFalse(link.connected)
            usb.plug()
            deadline = time.monotonic() + 2.0
            while not link.connected and time.monotonic() < deadline:
                time.sleep(0.01)
            self.assertTrue(link.connected)
            self.assertEqual(link.epoch, 2)
        finally:
            link.close()


class RealPyserialPathTests(unittest.TestCase):
    """pyserial's loop:// device echoes writes back as reads: exercises SerialTransport for real."""

    def test_serial_transport_loopback(self):
        t = SerialTransport("loop://")
        try:
            self.assertEqual(t.read(), b"")
            t.write(p.Arm().encode())
            deadline = time.monotonic() + 1.0
            data = b""
            while not data and time.monotonic() < deadline:
                data = t.read()
            self.assertEqual(data, b"ARM*5E\n")
        finally:
            t.close()

    def test_serial_transport_after_close_raises_transport_error(self):
        t = SerialTransport("loop://")
        t.close()
        with self.assertRaises(TransportError):
            t.read()
        with self.assertRaises(TransportError):
            t.write(b"x")

    def test_missing_port_raises_transport_error(self):
        with self.assertRaises(TransportError):
            SerialTransport("COM99")

    def test_link_over_loopback_sees_its_own_echo_as_unexpected(self):
        link = Esp32Link(serial_factory("loop://"), silence_timeout=None)
        try:
            link.poll()
            self.assertTrue(link.connected)
            self.assertTrue(link.arm())
            deadline = time.monotonic() + 1.0
            while link.stats.unexpected == 0 and time.monotonic() < deadline:
                link.poll()
                time.sleep(0.005)
            self.assertEqual(link.stats.unexpected, 1)       # ARM came back: not telemetry
            self.assertIsNone(link.latest_telemetry())
        finally:
            link.close()

    def test_link_with_missing_port_keeps_retrying_without_crashing(self):
        clock = Clock()
        link = Esp32Link(serial_factory("COM99"), clock=clock)
        for _ in range(5):
            clock.advance(1.0)
            link.poll()
        self.assertFalse(link.connected)
        self.assertIn("connect", link.last_error)


if __name__ == "__main__":
    unittest.main()
