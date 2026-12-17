"""Pi heartbeat output and the Pico fan decision, end to end."""

import unittest

from tests.helpers import Clock, load_firmware
import fan_signal
from fan_signal import PicoSignal

fw = load_firmware()


class FakeOutput:
    def __init__(self, pin):
        self.value = 0
        self.closed = False

    def toggle(self):
        self.value = 1 - self.value

    def off(self):
        self.value = 0

    def close(self):
        self.closed = True


def make():
    clock = Clock()
    signal = PicoSignal(17, output_factory=FakeOutput, clock=clock, start_thread=False)
    return signal, clock


def simulate(signal, clock, seconds, active, pico=None, t0=0, refresh=True):
    """Advance 5 ms steps; Pi main loop calls update() every 100 ms."""
    fans = []
    steps = int(seconds / 0.005)
    for i in range(steps):
        if refresh and i % 20 == 0:
            signal.update(active)
        signal.step()
        clock.advance(0.005)
        if pico is not None:
            now_ms = t0 + int((clock() - 1000.0) * 1000)
            fans.append(pico.update(signal.output.value, now_ms))
    return fans


class PicoSignalTest(unittest.TestCase):
    def test_square_wave_while_active(self):
        signal, clock = make()
        levels = []
        for i in range(200):  # 1 s
            if i % 20 == 0:
                signal.update(True)
            signal.step()
            levels.append(signal.output.value)
            clock.advance(0.005)
        rises = sum(1 for a, b in zip(levels, levels[1:]) if not a and b)
        self.assertIn(rises, (2, 3))
        self.assertTrue(signal.beating)

    def test_off_when_inactive(self):
        signal, clock = make()
        signal.update(True)
        signal.step()
        self.assertEqual(signal.output.value, 1)
        signal.update(False)
        self.assertEqual(signal.output.value, 0)
        self.assertFalse(signal.beating)

    def test_stops_by_itself_when_main_loop_freezes(self):
        signal, clock = make()
        signal.update(True)
        for _ in range(400):  # 2 s without update()
            signal.step()
            clock.advance(0.005)
        self.assertEqual(signal.output.value, 0)
        self.assertFalse(signal.beating)

    def test_close_leaves_line_low(self):
        signal, clock = make()
        signal.update(True)
        signal.step()
        signal.close()
        self.assertEqual(signal.output.value, 0)
        self.assertTrue(signal.output.closed)

    def test_thread_mode_runs(self):
        signal = PicoSignal(17, output_factory=FakeOutput)
        try:
            signal.update(True)
            import time
            time.sleep(0.05)
            self.assertTrue(signal.beating)
        finally:
            signal.close()
        self.assertEqual(signal.output.value, 0)


class EndToEndFanTest(unittest.TestCase):
    """Pi PicoSignal -> wire -> Pico FanHeartbeat."""

    def test_fan_starts_and_stops_with_drowsiness(self):
        signal, clock = make()
        pico = fw.FanHeartbeat(0, 0)
        on_phase = simulate(signal, clock, 3.0, True, pico)
        first_on = on_phase.index(True) * 5
        self.assertLess(first_on, 600)               # fan on within ~0.5 s
        self.assertTrue(all(on_phase[first_on // 5:]))  # and stays on
        off_phase = simulate(signal, clock, 2.0, False, pico, t0=3000)
        last_on = max(i for i, on in enumerate(off_phase) if on) * 5 if any(off_phase) else 0
        self.assertLessEqual(last_on, fw.FAN_TIMEOUT_MS + 50)
        self.assertFalse(off_phase[-1])

    def test_pi_freeze_turns_fan_off(self):
        signal, clock = make()
        pico = fw.FanHeartbeat(0, 0)
        simulate(signal, clock, 2.0, True, pico)
        frozen = simulate(signal, clock, 3.0, True, pico, t0=2000, refresh=False)
        self.assertFalse(frozen[-1])
        self.assertLess(max(i for i, on in enumerate(frozen) if on) * 5,
                        int(fan_signal.HOLD * 1000) + fw.FAN_TIMEOUT_MS + 100)


if __name__ == "__main__":
    unittest.main()
