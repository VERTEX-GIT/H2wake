"""Pi-side UART link: rate limit, reconnect, partial input, ACK status."""

import logging
import unittest

from tests.helpers import Clock
import pico_tracking
from pico_tracking import PicoTracker
from uart_protocol import frame, unframe


class SerialTimeoutException(Exception):
    """Same name as pyserial's; the tracker treats it as 'drop packet'."""


class FakeSerial:
    def __init__(self):
        self.written = bytearray()
        self.incoming = bytearray()
        self.fail_write = None
        self.fail_read = None
        self.closed = False

    def write(self, data):
        if self.fail_write:
            error, self.fail_write = self.fail_write, None
            raise error
        self.written += data

    @property
    def in_waiting(self):
        if self.fail_read:
            error, self.fail_read = self.fail_read, None
            raise error
        return len(self.incoming)

    def read(self, n):
        data, self.incoming = bytes(self.incoming[:n]), self.incoming[n:]
        return data

    def close(self):
        self.closed = True

    def payloads(self):
        return [unframe(l) for l in self.written.decode().split("\n") if l]


class Factory:
    def __init__(self):
        self.ports = []
        self.fail = 0

    def __call__(self, name):
        if self.fail:
            self.fail -= 1
            raise OSError(f"could not open port {name}")
        port = FakeSerial()
        self.ports.append(port)
        return port


def make(fail=0):
    clock = Clock()
    factory = Factory()
    factory.fail = fail
    tracker = PicoTracker("/dev/serial0", serial_factory=factory, clock=clock,
                          logger=logging.getLogger("test.pico"))
    return tracker, factory, clock


class TrackerTest(unittest.TestCase):
    def setUp(self):
        logging.getLogger("test.pico").setLevel(logging.CRITICAL)

    def test_target_packets_rate_limited_and_clamped(self):
        tracker, factory, clock = make()
        for _ in range(10):
            tracker.send_target(5.0, -0.25)
            clock.advance(0.01)
        payloads = factory.ports[0].payloads()
        self.assertEqual(payloads.count("T 1000 -250"), 2)  # 0.1 s at 70 ms spacing
        self.assertIn("P", payloads)  # initial ping

    def test_no_face_heartbeat(self):
        tracker, factory, clock = make()
        tracker.send_no_face()
        clock.advance(0.1)
        tracker.send_no_face()
        self.assertEqual(factory.ports[0].payloads().count("N"), 2)

    def test_open_failure_retries_later(self):
        tracker, factory, clock = make(fail=2)
        self.assertEqual(tracker.link_status, pico_tracking.LINK_OFFLINE)
        tracker.send_target(0, 0)
        self.assertEqual(len(factory.ports), 0)
        clock.advance(pico_tracking.RECONNECT_INTERVAL + 0.01)
        tracker.send_target(0, 0)          # second failure
        self.assertEqual(len(factory.ports), 0)
        clock.advance(pico_tracking.RECONNECT_INTERVAL + 0.01)
        tracker.send_target(0.5, 0)
        self.assertEqual(len(factory.ports), 1)
        self.assertIn("T 500 0", factory.ports[0].payloads())

    def test_write_error_reconnects(self):
        tracker, factory, clock = make()
        factory.ports[0].fail_write = OSError("I/O error")
        clock.advance(0.1)
        tracker.send_target(0.2, 0)
        self.assertTrue(factory.ports[0].closed)
        self.assertEqual(tracker.link_status, pico_tracking.LINK_OFFLINE)
        clock.advance(pico_tracking.RECONNECT_INTERVAL + 0.1)
        tracker.send_target(0.2, 0)
        self.assertEqual(len(factory.ports), 2)
        self.assertEqual(tracker.stats["reconnects"], 1)

    def test_write_timeout_only_drops_packet(self):
        tracker, factory, clock = make()
        clock.advance(0.1)
        factory.ports[0].fail_write = SerialTimeoutException("Write timeout")
        tracker.send_target(0.2, 0)
        self.assertFalse(factory.ports[0].closed)
        self.assertEqual(tracker.stats["dropped"], 1)

    def test_read_error_reconnects(self):
        tracker, factory, clock = make()
        factory.ports[0].fail_read = OSError("device disconnected")
        tracker.poll()
        self.assertTrue(factory.ports[0].closed)

    def test_pong_sets_link_ok_then_times_out(self):
        tracker, factory, clock = make()
        self.assertEqual(tracker.link_status, pico_tracking.LINK_NO_REPLY)
        reply = frame("PONG fw=2.0.0 proto=2 state=IDLE")
        factory.ports[0].incoming += reply[:10]          # partial line
        tracker.poll()
        self.assertEqual(tracker.link_status, pico_tracking.LINK_NO_REPLY)
        clock.advance(0.01)
        factory.ports[0].incoming += reply[10:]
        tracker.poll()
        self.assertEqual(tracker.link_status, pico_tracking.LINK_OK)
        self.assertEqual(tracker.firmware, "2.0.0")
        self.assertEqual(tracker.describe(), "OK IDLE")
        clock.advance(pico_tracking.REPLY_TIMEOUT + 1)
        self.assertEqual(tracker.link_status, pico_tracking.LINK_NO_REPLY)

    def test_garbage_and_bad_checksums_counted(self):
        tracker, factory, clock = make()
        factory.ports[0].incoming += b"\xff\xfe\nPONG fw=1*00\n"
        tracker.poll()
        self.assertEqual(tracker.link_status, pico_tracking.LINK_NO_REPLY)
        self.assertEqual(tracker.stats["rx_bad"], 1)

    def test_protocol_mismatch_warns(self):
        tracker, factory, clock = make()
        factory.ports[0].incoming += frame("PONG fw=1.0.0 proto=1 state=IDLE")
        with self.assertLogs("test.pico", level="WARNING") as logs:
            tracker.poll()
        self.assertTrue(any("upload the current pico/main.py" in m for m in logs.output))

    def test_pico_log_lines_forwarded(self):
        tracker, factory, clock = make()
        factory.ports[0].incoming += frame("LOG fan ON")
        with self.assertLogs("test.pico", level="INFO") as logs:
            tracker.poll()
        self.assertTrue(any("[PICO] fan ON" in m for m in logs.output))

    def test_pings_repeat(self):
        tracker, factory, clock = make()
        for _ in range(5):
            clock.advance(pico_tracking.PING_INTERVAL)
            tracker.poll()
        self.assertGreaterEqual(factory.ports[0].payloads().count("P"), 5)


if __name__ == "__main__":
    unittest.main()
