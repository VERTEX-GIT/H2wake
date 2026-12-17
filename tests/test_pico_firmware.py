"""Pico firmware logic: parser, servo limits/dead zone, fan heartbeat, states."""

import unittest

from tests.helpers import FakePin, FakePWM, FakeUART, MsClock, install_fakes, load_firmware

fw = load_firmware()


def framed(payload):
    return ("\n" + fw.frame(payload)).encode()


class ChecksumTest(unittest.TestCase):
    def test_round_trip(self):
        line = fw.frame("T 120 -45").strip()
        self.assertEqual(fw.unframe(line), "T 120 -45")

    def test_lowercase_hex_accepted(self):
        payload = "T 1 2"
        self.assertEqual(fw.unframe(payload + "*" + fw.checksum(payload).lower()), payload)

    def test_wrong_checksum_rejected(self):
        self.assertIsNone(fw.unframe("T 120 -45*00"))

    def test_corrupted_digit_rejected(self):
        good = fw.frame("T 500 300").strip()
        self.assertIsNone(fw.unframe(good.replace("500", "50")))

    def test_missing_checksum(self):
        self.assertIsNone(fw.unframe("T 1 2"))
        self.assertEqual(fw.unframe("T 1 2", require_checksum=False), "T 1 2")

    def test_bad_checksum_length(self):
        self.assertIsNone(fw.unframe("T 1 2*1"))
        self.assertIsNone(fw.unframe("T 1 2*"))
        self.assertIsNone(fw.unframe(""))


class ParseTargetTest(unittest.TestCase):
    def test_valid(self):
        self.assertEqual(fw.parse_target("T 0 0"), (0, 0))
        self.assertEqual(fw.parse_target("T -1000 1000"), (-1000, 1000))
        self.assertEqual(fw.parse_target("T +5 -7"), (5, -7))

    def test_out_of_range(self):
        self.assertIsNone(fw.parse_target("T 1001 0"))
        self.assertIsNone(fw.parse_target("T 0 -1001"))

    def test_malformed(self):
        for text in ("T", "T 1", "T 1 2 3", "X 1 2", "T a 2", "T 1.5 2", "T 1e3 0",
                     "T 0x10 0", "T - 0", "T 99999999 0", "t 1 2", ""):
            self.assertIsNone(fw.parse_target(text), text)


class LineReaderTest(unittest.TestCase):
    def test_split_across_chunks(self):
        reader = fw.LineReader()
        self.assertEqual(reader.feed(b"T 1", 0), [])
        self.assertEqual(reader.feed(b"0 2", 10), [])
        self.assertEqual(reader.feed(b"0\nT 3 4\n", 20), ["T 10 20", "T 3 4"])

    def test_crlf_and_blank_lines(self):
        reader = fw.LineReader()
        self.assertEqual(reader.feed(b"\r\n\r\nP\r\n", 0), ["P"])

    def test_noise_byte_discards_line(self):
        reader = fw.LineReader()
        self.assertEqual(reader.feed(b"T 1\xff0 2\nT 5 6\n", 0), ["T 5 6"])
        self.assertEqual(reader.dropped, 1)

    def test_overflow_discards_line(self):
        reader = fw.LineReader(max_length=10)
        self.assertEqual(reader.feed(b"X" * 50 + b"\nP\n", 0), ["P"])

    def test_stale_partial_line_dropped(self):
        reader = fw.LineReader(partial_timeout_ms=50)
        reader.feed(b"T 900", 0)         # sender stopped mid-line
        lines = reader.feed(b"P\n", 200)  # much later
        self.assertEqual(lines, ["P"])

    def test_partial_line_within_timeout_kept(self):
        reader = fw.LineReader(partial_timeout_ms=50)
        reader.feed(b"T 9", 0)
        self.assertEqual(reader.feed(b"0 1\n", 20), ["T 90 1"])

    def test_accepts_str_chunks(self):
        reader = fw.LineReader()
        self.assertEqual(reader.feed("status\n", 0), ["status"])


def axis(direction=1, **override):
    config = dict(fw.SERVO_DEFAULTS["pan"], direction=direction)
    config.update(override)
    return fw.Axis("pan", config)


class AxisTest(unittest.TestCase):
    def test_dead_zone_does_not_move(self):
        a = axis()
        for offset in (0, 50, -50, fw.DEAD_ZONE, -fw.DEAD_ZONE):
            self.assertFalse(a.track_step(offset, 100))
        self.assertEqual(a.angle, 90)

    def test_just_outside_dead_zone_moves(self):
        a = axis()
        self.assertTrue(a.track_step(fw.DEAD_ZONE + 50, 100))
        self.assertGreater(a.angle, 90)

    def test_speed_at_full_offset(self):
        a = axis()
        a.track_step(1000, 100)
        self.assertAlmostEqual(a.angle, 90 + fw.MAX_SPEED_DPS * 0.1)

    def test_direction(self):
        a, b = axis(1), axis(-1)
        a.track_step(800, 100)
        b.track_step(800, 100)
        self.assertGreater(a.angle, 90)
        self.assertLess(b.angle, 90)
        c = axis(1)
        c.track_step(-800, 100)
        self.assertLess(c.angle, 90)

    def test_zero_elapsed_does_not_move(self):
        a = axis()
        self.assertFalse(a.track_step(1000, 0))

    def test_limits_hold_after_many_steps(self):
        a = axis()
        for _ in range(500):
            a.track_step(1000, 100)
        self.assertEqual(a.angle, 120)
        self.assertFalse(a.track_step(1000, 100))
        for _ in range(500):
            a.track_step(-1000, 100)
        self.assertEqual(a.angle, 60)

    def test_pulse_mapping(self):
        a = axis(min=0, max=180)
        self.assertEqual(a.pulse_us(0), 1000)
        self.assertEqual(a.pulse_us(90), 1500)
        self.assertEqual(a.pulse_us(180), 2000)

    def test_trim_and_absolute_clamp(self):
        a = axis(trim_us=20)
        self.assertEqual(a.pulse_us(90), 1520)
        wild = axis(pulse_0_us=0, pulse_180_us=5000, min=0, max=180)
        self.assertEqual(wild.pulse_us(0), fw.PULSE_ABS_MIN_US)
        self.assertEqual(wild.pulse_us(180), fw.PULSE_ABS_MAX_US)

    def test_reversed_pulse_range(self):
        a = axis(pulse_0_us=2000, pulse_180_us=1000, min=0, max=180)
        self.assertEqual(a.pulse_us(0), 2000)
        self.assertEqual(a.pulse_us(180), 1000)

    def test_center_clamped_into_limits(self):
        self.assertEqual(axis(center=150).center, 120)

    def test_invalid_config(self):
        with self.assertRaises(ValueError):
            axis(min=120, max=60)
        with self.assertRaises(ValueError):
            axis(max=200)
        with self.assertRaises(ValueError):
            axis(center=float("nan"))

    def test_move_to_slew_and_clamp(self):
        a = axis()
        a.move_to(200, speed_dps=10)
        self.assertEqual(a.goal, 120)
        a.slew_step(1000)
        self.assertAlmostEqual(a.angle, 100)
        for _ in range(10):
            a.slew_step(1000)
        self.assertEqual(a.angle, 120)
        self.assertTrue(a.at_goal())

    def test_move_to_rejects_nan(self):
        with self.assertRaises(ValueError):
            axis().move_to(float("nan"))


class FanHeartbeatTest(unittest.TestCase):
    def run_signal(self, hb, levels, start, step=5):
        """Feed (level, duration_ms) segments; return list of (t, on)."""
        t = start
        out = []
        for level, duration in levels:
            end = t + duration
            while t < end:
                out.append((t, hb.update(level, t)))
                t += step
        return t, out

    def heartbeat(self, periods):
        return [(1, 200), (0, 200)] * periods

    def test_valid_heartbeat_turns_on_then_times_out(self):
        hb = fw.FanHeartbeat(0, 0)
        t, out = self.run_signal(hb, self.heartbeat(5), 0)
        first_on = next(time for time, on in out if on)
        self.assertLess(first_on, 500)
        self.assertTrue(out[-1][1])
        t, out = self.run_signal(hb, [(0, 1500)], t)
        off_at = next(time for time, on in out if not on)
        self.assertLessEqual(off_at - (t - 1500), fw.FAN_TIMEOUT_MS)
        self.assertFalse(out[-1][1])

    def test_single_glitch_does_not_turn_on(self):
        hb = fw.FanHeartbeat(0, 0)
        _, out = self.run_signal(hb, [(0, 100), (1, 30), (0, 2000)], 0)
        self.assertFalse(any(on for _, on in out))

    def test_short_spikes_are_debounced(self):
        hb = fw.FanHeartbeat(0, 0)
        _, out = self.run_signal(hb, [(1, 5), (0, 200)] * 10, 0)
        self.assertFalse(any(on for _, on in out))

    def test_fast_noise_edges_ignored(self):
        hb = fw.FanHeartbeat(0, 0)
        _, out = self.run_signal(hb, [(1, 30), (0, 30)] * 20, 0)
        self.assertFalse(any(on for _, on in out))

    def test_stuck_high_turns_off(self):
        hb = fw.FanHeartbeat(0, 0)
        t, _ = self.run_signal(hb, self.heartbeat(3), 0)
        t, out = self.run_signal(hb, [(1, 2000)], t)
        self.assertFalse(out[-1][1])

    def test_high_at_boot_is_not_an_edge(self):
        hb = fw.FanHeartbeat(1, 0)
        _, out = self.run_signal(hb, [(1, 3000)], 0)
        self.assertFalse(any(on for _, on in out))

    def test_slow_edges_do_not_form_heartbeat(self):
        hb = fw.FanHeartbeat(0, 0)
        _, out = self.run_signal(hb, [(1, 100), (0, 1100)] * 4, 0)
        self.assertFalse(any(on for _, on in out))

    def test_force_is_bounded(self):
        hb = fw.FanHeartbeat(0, 0)
        hb.force(0, 60_000)
        self.assertTrue(hb.update(0, fw.FAN_TEST_MAX_MS - 1))
        self.assertFalse(hb.update(0, fw.FAN_TEST_MAX_MS + 1))


def controller():
    pan = fw.Axis("pan", fw.SERVO_DEFAULTS["pan"])
    tilt = fw.Axis("tilt", fw.SERVO_DEFAULTS["tilt"])
    ctrl = fw.Controller(pan, tilt, 0)
    ctrl.attached(0)
    return ctrl


class ControllerTest(unittest.TestCase):
    def test_tracking_hold_return_idle(self):
        ctrl = controller()
        t = 0
        for _ in range(20):
            t += 70
            ctrl.on_packet(t)
            ctrl.on_target(1000, 0, t)
            ctrl.tick(t)
        self.assertEqual(ctrl.state, fw.STATE_TRACKING)
        moved = ctrl.pan.angle
        self.assertGreater(moved, 90)

        t += fw.TARGET_STALE_MS + 10
        ctrl.tick(t)
        self.assertEqual(ctrl.state, fw.STATE_HOLD)
        t += fw.RETURN_AFTER_MS - 100
        ctrl.tick(t)
        self.assertEqual(ctrl.state, fw.STATE_HOLD)
        self.assertEqual(ctrl.pan.angle, moved)  # holds while waiting

        t += 200
        ctrl.tick(t)
        self.assertEqual(ctrl.state, fw.STATE_RETURN)
        for _ in range(300):
            t += 20
            ctrl.tick(t)
        self.assertEqual(ctrl.state, fw.STATE_IDLE)
        self.assertEqual(ctrl.pan.angle, 90)

    def test_return_is_slow(self):
        ctrl = controller()
        ctrl.pan.angle = 120
        ctrl._enter(fw.STATE_HOLD, 0)
        ctrl.tick(fw.RETURN_AFTER_MS)
        before = ctrl.pan.angle
        ctrl.tick(fw.RETURN_AFTER_MS + 100)
        self.assertLessEqual(before - ctrl.pan.angle, fw.RETURN_SPEED_DPS * 0.1 + 1e-9)

    def test_resume_does_not_jump(self):
        ctrl = controller()
        ctrl.on_target(1000, 1000, 0)
        ctrl.tick(10_000)  # long gap -> HOLD
        before = ctrl.pan.angle
        ctrl.on_target(1000, 1000, 10_000)
        self.assertEqual(ctrl.pan.angle, before)  # first packet after a gap
        ctrl.on_target(1000, 1000, 10_070)
        self.assertGreater(ctrl.pan.angle, before)

    def test_min_update_interval(self):
        ctrl = controller()
        ctrl.on_target(1000, 0, 0)
        ctrl.on_target(1000, 0, 70)
        angle = ctrl.pan.angle
        self.assertFalse(ctrl.on_target(1000, 0, 80))  # < MIN_UPDATE_MS
        self.assertEqual(ctrl.pan.angle, angle)

    def test_step_capped(self):
        ctrl = controller()
        ctrl.on_target(1000, 0, 0)
        ctrl.on_target(1000, 0, 300)  # still TRACKING? stale is 400 ms
        self.assertAlmostEqual(ctrl.pan.angle, 90 + fw.MAX_SPEED_DPS * fw.MAX_STEP_MS / 1000)

    def test_test_mode_ignores_targets_and_times_out(self):
        ctrl = controller()
        ctrl.start_test(0, timeout_ms=1000)
        self.assertFalse(ctrl.on_target(1000, 1000, 100))
        self.assertEqual(ctrl.pan.angle, 90)
        ctrl.tick(1001)
        self.assertEqual(ctrl.state, fw.STATE_HOLD)

    def test_sweep_sequence(self):
        ctrl = controller()
        ctrl.start_test(0)
        ctrl.sweep = [("pan", 60), ("pan", 120), ("pan", 90)]
        seen = set()
        t = 0
        for _ in range(2000):
            t += 20
            ctrl.tick(t)
            seen.add(round(ctrl.pan.angle))
        self.assertIn(60, seen)
        self.assertIn(120, seen)
        self.assertEqual(ctrl.pan.angle, 90)

    def test_link_lost_and_restored_events(self):
        ctrl = controller()
        ctrl.on_packet(0)
        ctrl.tick(fw.LINK_TIMEOUT_MS + 1)
        self.assertFalse(ctrl.link_up)
        ctrl.on_packet(fw.LINK_TIMEOUT_MS + 50)
        self.assertTrue(ctrl.link_up)
        self.assertIn("link lost", ctrl.events)


class CalibrationMergeTest(unittest.TestCase):
    def test_overrides_and_rejections(self):
        saved = {"pan": {"center": 95, "direction": -1, "gpio": 3, "min": "x"},
                 "tilt": {"min": 150, "max": 100}}
        merged, errors = fw.merge_calibration(fw.SERVO_DEFAULTS, saved)
        self.assertEqual(merged["pan"]["center"], 95)
        self.assertEqual(merged["pan"]["direction"], -1)
        self.assertEqual(merged["pan"]["gpio"], 14)       # pins are never overridden
        self.assertEqual(merged["pan"]["min"], 60)        # bad value ignored
        self.assertEqual(merged["tilt"], fw.SERVO_DEFAULTS["tilt"])  # invalid -> defaults
        self.assertIn("pan.min", errors)
        self.assertIn("tilt", errors)

    def test_garbage_file_content(self):
        merged, _ = fw.merge_calibration(fw.SERVO_DEFAULTS, ["not", "a", "dict"])
        self.assertEqual(merged["pan"], fw.SERVO_DEFAULTS["pan"])


class FirmwareHardwareTest(unittest.TestCase):
    """Whole firmware loop against fake Pin/PWM/UART/WDT."""

    def setUp(self):
        self.fw = load_firmware()
        self.clock = MsClock()
        install_fakes(self.fw, self.clock)
        self.fw.load_calibration = lambda: ({}, None)
        self.firmware = self.fw.Firmware(usb=False)
        self.uart = FakeUART.instances[-1]

    def loop(self, ms, step=5):
        end = self.clock.now + ms
        while self.clock.now < end:
            self.firmware.loop_once()
            self.clock.sleep(step)

    def send(self, payload):
        self.uart.rx += ("\n" + self.fw.frame(payload)).encode()

    def test_fan_off_before_anything_else(self):
        fan = FakePin.registry[self.fw.FAN_GPIO]
        self.assertEqual(fan.history[0], 1 - self.fw.FAN_ACTIVE_LEVEL)

    def test_boot_attaches_one_servo_at_a_time_at_center(self):
        self.firmware.start()
        self.assertEqual(len(FakePWM.instances), 2)
        for pwm in FakePWM.instances:
            self.assertEqual(pwm.frequency, 50)
            self.assertEqual(pwm.pulses_ns[0], 1_500_000)  # center, 90 deg
        self.assertIsNotNone(self.firmware.wdt)
        self.assertEqual(self.firmware.controller.state, self.fw.STATE_IDLE)

    def test_tracking_over_uart_and_bad_packets(self):
        self.firmware.start()
        for _ in range(10):
            self.send("T 800 0")
            self.loop(70)
        self.assertGreater(self.firmware.controller.pan.angle, 90)
        self.assertEqual(self.firmware.controller.tilt.angle, 90)
        pan_pwm = FakePWM.instances[0]
        self.assertGreater(pan_pwm.pulses_ns[-1], 1_500_000)

        self.uart.rx += b"\nT 999 0*00\n\nT 5000 0" + b"*" + self.fw.checksum("T 5000 0").encode() + b"\n"
        self.uart.rx += b"\x00\xff\xfeT 1 1\n"
        self.loop(20)
        self.assertGreaterEqual(self.firmware.stats["rx_bad"], 2)

    def test_ping_and_status_replies(self):
        self.firmware.start()
        self.uart.tx.clear()
        self.send("P")
        self.send("S")
        self.loop(10)
        lines = [self.fw.unframe(l) for l in self.uart.lines()]
        self.assertTrue(any(l and l.startswith("PONG fw=") for l in lines))
        self.assertTrue(any(l and l.startswith("STAT ") for l in lines))

    def test_fan_follows_heartbeat_on_gp16(self):
        self.firmware.start()
        signal = FakePin.registry[self.fw.FAN_SIGNAL_GPIO]
        fan = FakePin.registry[self.fw.FAN_GPIO]
        for _ in range(4):
            signal.level = 1
            self.loop(200)
            signal.level = 0
            self.loop(200)
        self.assertEqual(fan.level, self.fw.FAN_ACTIVE_LEVEL)
        self.loop(1300)
        self.assertEqual(fan.level, 1 - self.fw.FAN_ACTIVE_LEVEL)

    def test_fan_independent_of_uart_loss(self):
        self.firmware.start()
        signal = FakePin.registry[self.fw.FAN_SIGNAL_GPIO]
        fan = FakePin.registry[self.fw.FAN_GPIO]
        self.uart.fail_reads = 100  # UART broken the whole time
        for _ in range(4):
            signal.level = 1
            self.loop(200)
            signal.level = 0
            self.loop(200)
        self.assertEqual(fan.level, self.fw.FAN_ACTIVE_LEVEL)

    def test_uart_errors_reinit(self):
        self.firmware.start()
        before = len(FakeUART.instances)
        self.uart.fail_reads = 3
        self.loop(30)
        self.assertEqual(len(FakeUART.instances), before + 1)
        self.assertTrue(self.uart.deinited)
        self.assertEqual(self.firmware.stats["uart_reinit"], 1)

    def test_fan_test_command_is_bounded(self):
        self.firmware.start()
        fan = FakePin.registry[self.fw.FAN_GPIO]
        self.send("X fan 100")
        self.loop(50)
        self.assertEqual(fan.level, self.fw.FAN_ACTIVE_LEVEL)
        self.loop(self.fw.FAN_TEST_MAX_MS)
        self.assertEqual(fan.level, 1 - self.fw.FAN_ACTIVE_LEVEL)

    def test_bad_commands_do_not_crash(self):
        self.firmware.start()
        self.uart.tx.clear()
        for payload in ("X pan nan", "X pan", "X set pan gpio 3", "X set pan min 200",
                        "X sweep roll", "X us pan 1500", "X bogus", "X fan inf"):
            self.send(payload)
        self.loop(50)
        replies = [self.fw.unframe(l) for l in self.uart.lines()]
        errors = [r for r in replies if r and r.startswith("ERR")]
        self.assertEqual(len(errors), 8, replies)
        self.assertEqual(self.firmware.controller.pan.gpio, 14)

    def test_calibration_commands(self):
        self.firmware.start()
        saved = {}
        self.fw.save_calibration = lambda axes: saved.update(
            {name: a.config() for name, a in axes.items()})
        for payload in ("X cal", "X set pan center 95", "X set tilt direction -1", "X save"):
            self.send(payload)
        self.loop(20)
        self.assertEqual(saved["pan"]["center"], 95)
        self.assertEqual(saved["tilt"]["direction"], -1)
        self.assertEqual(self.firmware.controller.state, self.fw.STATE_TEST)

    def test_keyboard_interrupt_disables_watchdog_and_fan(self):
        fw = self.fw
        fan = None

        class Boom(fw.Firmware):
            def run(inner):
                nonlocal fan
                fan = FakePin.registry[fw.FAN_GPIO]
                inner.start()
                fan.value(fw.FAN_ACTIVE_LEVEL)
                raise KeyboardInterrupt

        fw.Firmware = Boom
        fw.main()
        self.assertEqual(fw.machine.mem32.get(0x4005B000), 1 << 30)  # CTRL clear alias
        self.assertEqual(fan.level, 1 - fw.FAN_ACTIVE_LEVEL)
        self.assertTrue(all(not p.active for p in FakePWM.instances))

    def test_unexpected_error_resets_with_fan_off(self):
        fw = self.fw

        class Boom(fw.Firmware):
            def run(inner):
                inner.fan.value(fw.FAN_ACTIVE_LEVEL)
                raise RuntimeError("boom")

        fw.Firmware = Boom
        fw.main()
        self.assertEqual(fw.machine.resets, 1)
        self.assertEqual(FakePin.registry[fw.FAN_GPIO].level, 1 - fw.FAN_ACTIVE_LEVEL)


if __name__ == "__main__":
    unittest.main()
