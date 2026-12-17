"""Pi PicoTracker <-> Pico firmware through a simulated wire.

Covers link loss and recovery, a cable cut in the middle of a packet,
and the Pi-side port disappearing and coming back.
"""

import logging
import unittest

from tests.helpers import FakeUART, MsClock, install_fakes, load_firmware
import pico_tracking
from pico_tracking import PicoTracker


class Wire:
    def __init__(self):
        self.connected = True
        self.pico_uart = None
        self.cut_after_bytes = None

    def to_pico(self, data):
        if not self.connected:
            return
        if self.cut_after_bytes is not None:
            data = data[:self.cut_after_bytes]
            self.connected = False
            self.cut_after_bytes = None
        self.pico_uart.rx += data


class PiPort:
    def __init__(self, wire):
        self.wire = wire
        self.closed = False

    def write(self, data):
        if self.wire.port_gone:
            raise OSError("device disconnected")
        self.wire.to_pico(data)

    @property
    def in_waiting(self):
        if self.wire.port_gone:
            raise OSError("device disconnected")
        return len(self.wire.pico_uart.tx) if self.wire.connected else 0

    def read(self, n):
        data = bytes(self.wire.pico_uart.tx[:n])
        del self.wire.pico_uart.tx[:n]
        return data

    def close(self):
        self.closed = True


class LinkTest(unittest.TestCase):
    def setUp(self):
        logging.getLogger("test.link").setLevel(logging.CRITICAL)
        self.fw = load_firmware()
        self.clock = MsClock()
        install_fakes(self.fw, self.clock)
        self.fw.load_calibration = lambda: ({}, None)
        self.firmware = self.fw.Firmware(usb=False)
        self.firmware.start()
        self.wire = Wire()
        self.wire.port_gone = False
        self.wire.pico_uart = FakeUART.instances[-1]
        self.opens = 0

        def factory(name):
            if self.wire.port_gone:
                raise OSError("No such file or directory: /dev/serial0")
            self.opens += 1
            return PiPort(self.wire)

        self.tracker = PicoTracker("/dev/serial0", serial_factory=factory,
                                   clock=lambda: self.clock.now / 1000,
                                   logger=logging.getLogger("test.link"))

    @property
    def ctrl(self):
        return self.firmware.controller

    def simulate(self, ms, face=(0.8, 0.0)):
        """Pi loop every 30 ms, Pico loop every 5 ms."""
        end = self.clock.now + ms
        while self.clock.now < end:
            if self.clock.now % 30 == 0:
                if face is None:
                    self.tracker.send_no_face()
                else:
                    self.tracker.send_target(*face)
            self.firmware.loop_once()
            self.clock.sleep(5)

    def test_track_lose_link_hold_return_recover(self):
        self.simulate(2000)
        self.assertEqual(self.ctrl.state, self.fw.STATE_TRACKING)
        self.assertGreater(self.ctrl.pan.angle, 92)
        self.assertEqual(self.tracker.link_status, pico_tracking.LINK_OK)

        self.wire.connected = False                  # cable pulled
        angle = self.ctrl.pan.angle
        self.simulate(self.fw.TARGET_STALE_MS + 50)
        self.assertEqual(self.ctrl.state, self.fw.STATE_HOLD)   # face data stale
        self.assertTrue(self.ctrl.link_up)
        self.simulate(self.fw.LINK_TIMEOUT_MS)
        self.assertFalse(self.ctrl.link_up)                     # link declared lost
        self.assertAlmostEqual(self.ctrl.pan.angle, angle)  # holds position

        self.simulate(self.fw.RETURN_AFTER_MS + 3000)
        self.assertEqual(self.ctrl.state, self.fw.STATE_IDLE)
        self.assertEqual(self.ctrl.pan.angle, 90)              # back at center
        self.assertEqual(self.tracker.link_status, pico_tracking.LINK_NO_REPLY)

        self.wire.connected = True                    # cable back
        self.simulate(2500)
        self.assertEqual(self.ctrl.state, self.fw.STATE_TRACKING)
        self.assertTrue(self.ctrl.link_up)
        self.assertGreater(self.ctrl.pan.angle, 90)
        self.assertEqual(self.tracker.link_status, pico_tracking.LINK_OK)

    def test_no_face_keeps_link_but_holds(self):
        self.simulate(1000)
        self.simulate(1000, face=None)
        self.assertTrue(self.ctrl.link_up)
        self.assertEqual(self.ctrl.state, self.fw.STATE_HOLD)

    def test_cut_mid_packet_never_moves_wrongly(self):
        self.simulate(500, face=(0.0, 0.0))                # dead zone: no motion
        self.assertEqual(self.ctrl.pan.angle, 90)
        self.wire.cut_after_bytes = 4                 # "\nT 0" then nothing
        self.simulate(300, face=(0.0, 0.0))
        self.wire.connected = True
        self.simulate(500, face=(0.0, 0.0))
        self.assertEqual(self.ctrl.pan.angle, 90)
        self.assertEqual(self.firmware.stats["rx_bad"], 0)

    def test_pi_port_disappears_and_returns(self):
        self.simulate(500)
        self.wire.port_gone = True
        self.simulate(3000)
        self.assertEqual(self.tracker.link_status, pico_tracking.LINK_OFFLINE)
        self.assertEqual(self.ctrl.state, self.fw.STATE_HOLD)
        self.wire.port_gone = False
        self.simulate(3000)
        self.assertGreaterEqual(self.opens, 2)
        self.assertEqual(self.tracker.link_status, pico_tracking.LINK_OK)
        self.assertEqual(self.ctrl.state, self.fw.STATE_TRACKING)


if __name__ == "__main__":
    unittest.main()
