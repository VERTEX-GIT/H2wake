"""Run the firmware's pure logic under a real MicroPython interpreter.

    micropython tests/micropython_smoke.py      (from the repository root)

Catches CPython-only syntax/APIs that the CPython unit tests cannot see.
"""

import sys

sys.path.insert(0, "pico")
import main as fw  # noqa: E402  (pico/main.py)

checks = 0


def check(condition, name):
    global checks
    checks += 1
    if not condition:
        raise AssertionError(name)


check(fw.unframe(fw.frame("T 120 -45").strip()) == "T 120 -45", "frame round trip")
check(fw.unframe("T 1 2*00") is None, "bad checksum")
check(fw.parse_target("T -1000 1000") == (-1000, 1000), "parse")
check(fw.parse_target("T 1.5 2") is None, "parse float")

reader = fw.LineReader()
check(reader.feed(b"T 1", 0) == [], "partial")
check(reader.feed(b"0 2\r\nT\xff 1\nP\n", 10) == ["T 10 2", "P"], "lines")
check(reader.feed("status\n", 20) == ["status"], "str chunk")

pan = fw.Axis("pan", fw.SERVO_DEFAULTS["pan"])
tilt = fw.Axis("tilt", fw.SERVO_DEFAULTS["tilt"])
check(not pan.track_step(fw.DEAD_ZONE, 100), "dead zone")
for _ in range(500):
    pan.track_step(1000, 100)
check(pan.angle == 120, "limit")
check(abs(fw.Axis("t", dict(fw.SERVO_DEFAULTS["pan"], min=0, max=180)).pulse_us(90) - 1500) < 1e-6,
      "pulse")
try:
    pan.move_to(float("nan"))
    check(False, "nan accepted")
except ValueError:
    check(True, "nan rejected")

hb = fw.FanHeartbeat(0, 0)
on = False
t = 0
for _ in range(5):
    for level in (1, 0):
        for _ in range(40):
            on = hb.update(level, t)
            t += 5
check(on, "heartbeat on")
for _ in range(300):
    on = hb.update(0, t)
    t += 5
check(not on, "heartbeat timeout")

pan = fw.Axis("pan", fw.SERVO_DEFAULTS["pan"])
ctrl = fw.Controller(pan, tilt, 0)
ctrl.attached(0)
ctrl.on_target(1000, 0, 0)
ctrl.on_target(1000, 0, 70)
check(ctrl.state == fw.STATE_TRACKING and pan.angle > 90, "tracking")
t = 70
for _ in range(1000):
    t += 20
    ctrl.tick(t)
check(ctrl.state == fw.STATE_IDLE and pan.angle == 90, "return to center")

merged, errors = fw.merge_calibration(fw.SERVO_DEFAULTS, {"pan": {"center": 95, "min": "x"}})
check(merged["pan"]["center"] == 95 and "pan.min" in errors, "merge")
check(fw.HELP.startswith("commands"), "help")
check(("%.1f" % pan.angle) == "90.0", "format")



# ---- whole Firmware object on fake hardware -------------------------------
class FakePin:
    OUT = 1
    IN = 0
    PULL_DOWN = 2
    pins = {}

    def __init__(self, gpio, mode=None, pull=None, value=None):
        self.level = value or 0
        FakePin.pins[gpio] = self

    def value(self, level=None):
        if level is None:
            return self.level
        self.level = level


class FakePWM:
    def __init__(self, pin):
        self.ns = []

    def freq(self, hz):
        pass

    def duty_ns(self, ns):
        self.ns.append(ns)

    def deinit(self):
        pass


class FakeUART:
    last = None

    def __init__(self, *args, **kwargs):
        self.rx = b""
        self.tx = b""
        FakeUART.last = self

    def any(self):
        return len(self.rx)

    def read(self, n):
        data = self.rx[:n]
        self.rx = self.rx[n:]
        return data

    def write(self, data):
        self.tx += data.encode() if isinstance(data, str) else data

    def deinit(self):
        pass


class FakeWDT:
    def __init__(self, timeout):
        pass

    def feed(self):
        pass


class FakeMachine:
    WDT = FakeWDT


fw.Pin = FakePin
fw.PWM = FakePWM
fw.UART = FakeUART
fw.machine = FakeMachine
fw.BOOT_DELAY_MS = 0
fw.ATTACH_GAP_MS = 0
fw.load_calibration = lambda: ({}, None)
fw.print = lambda *a: None
firmware = fw.Firmware(usb=False)
firmware.start()
uart = FakeUART.last
for payload in ("T 900 0", "P", "S", "X pan nan", "X set pan center 95"):
    uart.rx += ("\n" + fw.frame(payload)).encode()
for _ in range(20):
    firmware.loop_once()
replies = [fw.unframe(line) for line in uart.tx.decode().split("\n") if line]
check(any(r and r.startswith("PONG") for r in replies), "pong")
check(any(r and r.startswith("STAT") for r in replies), "stat")
check(any(r and r.startswith("ERR") for r in replies), "err reply")
check(firmware.controller.pan.center == 95, "set command")
check(FakePin.pins[fw.FAN_GPIO].level == 1 - fw.FAN_ACTIVE_LEVEL, "fan off")

print("micropython smoke OK:", checks, "checks on", sys.implementation.name)
