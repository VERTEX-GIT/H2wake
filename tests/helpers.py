"""Shared test helpers: import the Pico firmware on CPython with fakes."""

import importlib.util
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))


def load_firmware():
    """Fresh copy of pico/main.py as a module (constants can be patched)."""
    spec = importlib.util.spec_from_file_location("pico_firmware", ROOT / "pico" / "main.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class Clock:
    def __init__(self, start=1000.0):
        self.now = start

    def __call__(self):
        return self.now

    def advance(self, seconds):
        self.now += seconds


class MsClock:
    def __init__(self, start=10_000):
        self.now = start

    def __call__(self):
        return self.now

    def sleep(self, ms):
        self.now += ms


# ---- fake MicroPython hardware ------------------------------------------

class FakePin:
    OUT = "out"
    IN = "in"
    PULL_DOWN = "pull_down"
    registry = {}

    def __init__(self, gpio, mode=None, pull=None, value=None):
        self.gpio = gpio
        self.mode = mode
        self.level = 0 if value is None else value
        self.history = [] if value is None else [value]
        FakePin.registry[gpio] = self

    def value(self, level=None):
        if level is None:
            return self.level
        self.level = level
        self.history.append(level)


class FakePWM:
    instances = []

    def __init__(self, pin):
        self.pin = pin
        self.pulses_ns = []
        self.frequency = None
        self.active = True
        FakePWM.instances.append(self)

    def freq(self, hz):
        self.frequency = hz

    def duty_ns(self, ns):
        self.pulses_ns.append(ns)

    def deinit(self):
        self.active = False


class FakeUART:
    instances = []

    def __init__(self, *args, **kwargs):
        self.rx = bytearray()
        self.tx = bytearray()
        self.fail_reads = 0
        self.deinited = False
        FakeUART.instances.append(self)

    def any(self):
        if self.fail_reads:
            self.fail_reads -= 1
            raise OSError("uart fault")
        return len(self.rx)

    def read(self, n):
        data, self.rx = bytes(self.rx[:n]), self.rx[n:]
        return data or None

    def write(self, data):
        self.tx += data.encode() if isinstance(data, str) else data

    def deinit(self):
        self.deinited = True

    def lines(self):
        return [l for l in self.tx.decode().split("\n") if l]


class FakeWDT:
    def __init__(self, timeout):
        self.timeout = timeout
        self.feeds = 0

    def feed(self):
        self.feeds += 1


class FakeMem32(dict):
    def __missing__(self, key):
        return 0xFFFFFFFF


class FakeMachine:
    def __init__(self):
        self.mem32 = FakeMem32()
        self.resets = 0
        self.WDT = FakeWDT

    def reset(self):
        self.resets += 1


def install_fakes(fw, clock):
    """Point a loaded firmware module at fake hardware and a fake clock."""
    FakePin.registry = {}
    FakePWM.instances = []
    FakeUART.instances = []
    fw.Pin = FakePin
    fw.PWM = FakePWM
    fw.UART = FakeUART
    fw.machine = FakeMachine()
    fw.ON_PICO = True
    fw.ticks_ms = clock
    fw.sleep_ms = clock.sleep
    fw.print = lambda *args, **kwargs: None  # keep test output readable
    return fw
