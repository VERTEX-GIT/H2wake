"""H2WAKE firmware for Raspberry Pi Pico H (MicroPython).

    +------------------------------------------------------------------+
    |  THIS FILE RUNS ON THE PICO H, NOT ON THE RASPBERRY PI 4B.       |
    |  Save it to the Pico as "main.py" (Thonny: File > Save as >      |
    |  Raspberry Pi Pico > main.py).  The Pi runs the repo-root        |
    |  main.py.  See docs/DEPLOYMENT_GUIDE.md.                         |
    +------------------------------------------------------------------+

What it does
  * Pan/tilt servos follow the face position sent by the Pi over UART0
    (GP0 TX / GP1 RX, 115200 8N1).
  * The fan follows a heartbeat on GP16 that the Pi toggles while the
    driver is drowsy.  The fan output (GP17) is switched off when the
    heartbeat stops, independently of the UART link.

Line protocol (ASCII, one message per line, "*XX" = XOR checksum in hex)
  Pi -> Pico   T <x> <y>*XX   face offset, -1000..1000 per axis
               N*XX           link alive, no face in view
               P*XX           ping           -> PONG ...
               S*XX           status         -> STAT ...
               X <cmd...>*XX  test/calibration command (see handle_command)
  Pico -> Pi   PONG fw=<v> proto=<n> state=<s>*XX
               STAT k=v ...*XX
               OK <text>*XX / ERR <text>*XX / LOG <text>*XX

The same commands can be typed without checksum in Thonny's shell while
this program runs (USB REPL), e.g. "status", "cal", "pan 95", "help".
"""

import sys

try:
    from time import sleep_ms, ticks_add, ticks_diff, ticks_ms  # MicroPython
except ImportError:  # CPython: the unit tests import this file on a PC.
    import time as _time

    def ticks_ms():
        return int(_time.monotonic() * 1000)

    def ticks_add(ticks, delta):
        return ticks + delta

    def ticks_diff(new, old):
        return new - old

    def sleep_ms(ms):
        _time.sleep(ms / 1000)

try:
    import machine
    from machine import Pin, PWM, UART
    ON_PICO = True
except ImportError:  # PC, or MicroPython unix port without Pin/PWM/UART
    machine = Pin = PWM = UART = None
    ON_PICO = False

FIRMWARE_VERSION = "2.0.0"
PROTOCOL_VERSION = 2

# =====================================================================
# Settings.  Servo values can also be changed without editing this file:
# run calibration ("cal" in Thonny or tools/pico_cli.py) and "save".  The
# saved values live in calibration.json on the Pico and override these.
# =====================================================================

UART_ID = 0
UART_BAUD = 115200
UART_TX_GPIO = 0          # Pico physical pin 1  -> Pi GPIO15 RXD (pin 10)
UART_RX_GPIO = 1          # Pico physical pin 2  <- Pi GPIO14 TXD (pin 8)

SERVO_PWM_HZ = 50
# Absolute safety clamp for any pulse we ever output, whatever the config.
PULSE_ABS_MIN_US = 500
PULSE_ABS_MAX_US = 2500

# Per-axis servo settings.
#   gpio        PWM output pin
#   direction   1 or -1; flip if the mount moves away from the face
#   min/center/max   allowed angle range in degrees (0..180 scale)
#   pulse_0_us / pulse_180_us   pulse width at 0 and 180 degrees
#   trim_us     fine offset added to every pulse
SERVO_DEFAULTS = {
    "pan": {
        "gpio": 14, "direction": 1, "min": 60, "center": 90, "max": 120,
        "pulse_0_us": 1000, "pulse_180_us": 2000, "trim_us": 0,
    },
    "tilt": {
        "gpio": 15, "direction": 1, "min": 65, "center": 90, "max": 115,
        "pulse_0_us": 1000, "pulse_180_us": 2000, "trim_us": 0,
    },
}
CALIBRATION_FILE = "calibration.json"

# Tracking behaviour (unchanged from firmware 1.x).
DEAD_ZONE = 90            # offsets within +-90/1000 do not move the servo
MAX_SPEED_DPS = 28        # tracking speed at full offset, degrees/second
MIN_UPDATE_MS = 30        # ignore targets that arrive faster than this
MAX_STEP_MS = 100         # cap on the time a single target may integrate

# Startup.  Standard hobby servos jump to the first commanded position, so
# we attach them one at a time at a predictable moment (boot), not when the
# first face appears in the middle of a demo.
BOOT_DELAY_MS = 1500      # let servo power settle; window to stop in Thonny
ATTACH_GAP_MS = 400       # pause between attaching pan and tilt
START_POSITION = "center"  # "center" for both axes

# Safe states when the face or the link goes away.
TARGET_STALE_MS = 400     # no T for this long -> HOLD (stay where we are)
RETURN_AFTER_MS = 5000    # HOLD this long -> slowly RETURN to center
RETURN_SPEED_DPS = 15     # speed for return-to-center and test moves
LINK_TIMEOUT_MS = 1500    # no valid packet at all -> link considered lost
RELAX_AFTER_MS = 0        # >0: detach PWM after this long idle (0 = never)

# Fan.  GP16 receives a square wave from the Pi while drowsy (edge every
# 200 ms -> rising edge every ~400 ms).  GP17 drives the fan driver input.
FAN_SIGNAL_GPIO = 16
FAN_GPIO = 17
FAN_ACTIVE_LEVEL = 1      # 1: fan driver turns on with a HIGH input
FAN_TIMEOUT_MS = 1200     # no rising edge for this long -> fan off
FAN_DEBOUNCE_MS = 15      # level must be stable this long to count
FAN_MIN_EDGES = 2         # valid rising edges needed before switching on
FAN_MIN_PERIOD_MS = 150   # rising edges closer than this are noise
FAN_MAX_PERIOD_MS = 1000  # edges further apart do not form a heartbeat
FAN_TEST_MAX_MS = 5000    # longest fan test a command may request

# Robustness.
WATCHDOG_ENABLED = True
WATCHDOG_MS = 4000        # RP2040 maximum is ~8300 ms
WATCHDOG_CTRL_CLR = 0x40058000 + 0x3000   # RP2040 WATCHDOG CTRL, clear alias
WATCHDOG_CTRL_ENABLE = 1 << 30
MAX_LINE_LENGTH = 48
PARTIAL_LINE_TIMEOUT_MS = 50   # unfinished line older than this is dropped
UART_REINIT_AFTER_ERRORS = 3
LOOP_SLEEP_MS = 2
RESTART_DELAY_MS = 2000   # after an unexpected error, reset the Pico

# =====================================================================
# Pure logic below (no hardware access) -- unit-tested on a PC.
# =====================================================================

STATE_BOOT = "BOOT"
STATE_IDLE = "IDLE"          # attached, holding start position, no face
STATE_TRACKING = "TRACKING"  # fresh face targets arriving
STATE_HOLD = "HOLD"          # face/link lost recently: hold last angle
STATE_RETURN = "RETURN"      # lost for long: moving slowly to center
STATE_TEST = "TEST"          # test/calibration: tracking ignored
STATE_RELAXED = "RELAXED"    # PWM detached (only if RELAX_AFTER_MS > 0)


def checksum(payload):
    value = 0
    for ch in payload:
        value ^= ord(ch)
    return "%02X" % value


def frame(payload):
    return payload + "*" + checksum(payload) + "\n"


def unframe(line, require_checksum=True):
    """Return the payload of a received line, or None if it is invalid."""
    line = line.strip()
    if not line:
        return None
    star = line.rfind("*")
    if star < 0:
        return None if require_checksum else line
    payload, given = line[:star], line[star + 1:]
    if len(given) != 2 or given.upper() != checksum(payload):
        return None
    return payload


def _parse_int(text):
    if not text:
        return None
    body = text[1:] if text[0] in "+-" else text
    if not body or len(body) > 6:
        return None
    for ch in body:
        if ch < "0" or ch > "9":
            return None
    return int(text)


def parse_target(payload):
    """'T x y' -> (x, y) within -1000..1000, otherwise None."""
    parts = payload.split()
    if len(parts) != 3 or parts[0] != "T":
        return None
    x = _parse_int(parts[1])
    y = _parse_int(parts[2])
    if x is None or y is None:
        return None
    if -1000 <= x <= 1000 and -1000 <= y <= 1000:
        return x, y
    return None


class LineReader:
    """Splits a byte stream into printable ASCII lines.

    Handles partial lines, CR/LF, noise bytes (a line containing any
    non-printable byte is discarded), overlong lines and lines left
    unfinished for longer than `partial_timeout_ms`.
    """

    def __init__(self, max_length=MAX_LINE_LENGTH,
                 partial_timeout_ms=PARTIAL_LINE_TIMEOUT_MS):
        self.max_length = max_length
        self.partial_timeout_ms = partial_timeout_ms
        self.buffer = []
        self.corrupt = False
        self.last_byte_ms = None
        self.dropped = 0

    def reset(self):
        if self.buffer or self.corrupt:
            self.dropped += 1
        self.buffer = []
        self.corrupt = False

    def feed(self, data, now_ms):
        lines = []
        if (self.last_byte_ms is not None and self.buffer
                and ticks_diff(now_ms, self.last_byte_ms) > self.partial_timeout_ms):
            self.reset()
        if data:
            self.last_byte_ms = now_ms
        for byte in data:
            if isinstance(byte, str):
                byte = ord(byte)
            if byte in (10, 13):
                if self.corrupt:
                    self.dropped += 1
                elif self.buffer:
                    lines.append("".join(self.buffer))
                self.buffer = []
                self.corrupt = False
            elif self.corrupt:
                continue
            elif byte < 32 or byte > 126 or len(self.buffer) >= self.max_length:
                self.corrupt = True
                self.buffer = []
            else:
                self.buffer.append(chr(byte))
        return lines


def _clamp(value, low, high):
    return low if value < low else high if value > high else value


def _finite(value, name="value"):
    value = float(value)
    if value != value or value in (float("inf"), float("-inf")):
        raise ValueError("%s must be a finite number" % name)
    return value


class Axis:
    """One servo axis: limits, direction, pulse mapping and slew moves."""

    def __init__(self, name, config):
        self.name = name
        self.configure(config)
        self.angle = self.center
        self.goal = None
        self.goal_speed = RETURN_SPEED_DPS

    def configure(self, config):
        self.gpio = int(config["gpio"])
        self.direction = -1 if int(config["direction"]) < 0 else 1
        minimum = _finite(config["min"], "min")
        maximum = _finite(config["max"], "max")
        if not 0 <= minimum < maximum <= 180:
            raise ValueError("%s: need 0 <= min < max <= 180" % self.name)
        self.minimum = minimum
        self.maximum = maximum
        self.center = _clamp(_finite(config["center"], "center"), minimum, maximum)
        self.pulse_0_us = _finite(config["pulse_0_us"], "pulse_0_us")
        self.pulse_180_us = _finite(config["pulse_180_us"], "pulse_180_us")
        self.trim_us = _finite(config.get("trim_us", 0), "trim_us")
        if hasattr(self, "angle"):
            self.angle = _clamp(self.angle, minimum, maximum)

    def config(self):
        return {
            "gpio": self.gpio, "direction": self.direction,
            "min": self.minimum, "center": self.center, "max": self.maximum,
            "pulse_0_us": self.pulse_0_us, "pulse_180_us": self.pulse_180_us,
            "trim_us": self.trim_us,
        }

    def pulse_us(self, angle=None):
        if angle is None:
            angle = self.angle
        span = self.pulse_180_us - self.pulse_0_us
        pulse = self.pulse_0_us + span * angle / 180 + self.trim_us
        return _clamp(pulse, PULSE_ABS_MIN_US, PULSE_ABS_MAX_US)

    def track_step(self, offset, elapsed_ms):
        """Velocity step toward the face; returns True if the angle changed."""
        if abs(offset) <= DEAD_ZONE or elapsed_ms <= 0:
            return False
        magnitude = (abs(offset) - DEAD_ZONE) / (1000 - DEAD_ZONE)
        sign = self.direction if offset > 0 else -self.direction
        step = sign * magnitude * MAX_SPEED_DPS * elapsed_ms / 1000
        return self._set(self.angle + step)

    def move_to(self, angle, speed_dps=RETURN_SPEED_DPS):
        self.goal = _clamp(_finite(angle, "angle"), self.minimum, self.maximum)
        self.goal_speed = speed_dps

    def slew_step(self, elapsed_ms):
        """Advance a pending move_to(); returns True if the angle changed."""
        if self.goal is None or elapsed_ms <= 0:
            return False
        max_step = self.goal_speed * elapsed_ms / 1000
        delta = self.goal - self.angle
        if abs(delta) <= max_step:
            changed = self._set(self.goal)
            self.goal = None
            return changed
        return self._set(self.angle + (max_step if delta > 0 else -max_step))

    def at_goal(self):
        return self.goal is None

    def _set(self, angle):
        angle = _clamp(angle, self.minimum, self.maximum)
        if angle == self.angle:
            return False
        self.angle = angle
        return True


class FanHeartbeat:
    """Fan on only while a plausible heartbeat arrives on the signal pin.

    A single glitch cannot switch the fan on: it needs FAN_MIN_EDGES
    debounced rising edges, each FAN_MIN_PERIOD_MS..FAN_MAX_PERIOD_MS
    apart.  The fan switches off FAN_TIMEOUT_MS after the last valid edge,
    whether the signal stops low, sticks high or the Pi dies.
    """

    def __init__(self, initial_level, now_ms):
        self.stable = 1 if initial_level else 0
        self.candidate = self.stable
        self.candidate_since = now_ms
        self.last_rise = None
        self.edges = 0
        self.on = False
        self.forced_until = None

    def force(self, now_ms, duration_ms):
        duration_ms = _clamp(int(duration_ms), 0, FAN_TEST_MAX_MS)
        self.forced_until = ticks_add(now_ms, duration_ms) if duration_ms else None

    def update(self, level, now_ms):
        level = 1 if level else 0
        if level != self.candidate:
            self.candidate = level
            self.candidate_since = now_ms
        elif (level != self.stable
              and ticks_diff(now_ms, self.candidate_since) >= FAN_DEBOUNCE_MS):
            self.stable = level
            if level:
                self._rising(now_ms)

        if self.last_rise is not None and ticks_diff(now_ms, self.last_rise) >= FAN_TIMEOUT_MS:
            self.last_rise = None
            self.edges = 0
            self.on = False

        if self.forced_until is not None:
            if ticks_diff(self.forced_until, now_ms) > 0:
                return True
            self.forced_until = None
        return self.on

    def _rising(self, now_ms):
        if self.last_rise is None:
            self.edges = 1
        else:
            period = ticks_diff(now_ms, self.last_rise)
            if period < FAN_MIN_PERIOD_MS:
                # Too fast to be the Pi heartbeat: treat the line as noisy,
                # switch off and start counting again from the next edge.
                self.edges = 0
                self.on = False
                return
            if self.edges == 0 or period > FAN_MAX_PERIOD_MS:
                self.edges = 1
            else:
                self.edges += 1
        self.last_rise = now_ms
        if self.edges >= FAN_MIN_EDGES:
            self.on = True


class Controller:
    """Servo state machine, independent of the fan."""

    def __init__(self, pan, tilt, now_ms):
        self.pan = pan
        self.tilt = tilt
        self.axes = {"pan": pan, "tilt": tilt}
        self.state = STATE_BOOT
        self.state_since = now_ms
        self.last_target_ms = None
        self.last_packet_ms = None
        self.last_tick_ms = now_ms
        self.link_up = False
        self.test_until = None
        self.sweep = []
        self.events = []

    def _enter(self, state, now_ms, reason=""):
        if state != self.state:
            self.events.append("state %s -> %s %s" % (self.state, state, reason))
            self.state = state
            self.state_since = now_ms

    def attached(self, now_ms):
        self._enter(STATE_IDLE, now_ms, "attached")

    def on_packet(self, now_ms):
        self.last_packet_ms = now_ms
        if not self.link_up:
            self.link_up = True
            self.events.append("link up")

    def on_target(self, x, y, now_ms):
        """Apply a face target; returns True if any servo angle changed."""
        if self.state in (STATE_TEST, STATE_BOOT):
            return False
        if self.last_target_ms is not None:
            elapsed = ticks_diff(now_ms, self.last_target_ms)
            if self.state == STATE_TRACKING and elapsed < MIN_UPDATE_MS:
                return False
            if self.state != STATE_TRACKING:
                elapsed = 0  # resume: do not integrate the time we were lost
        else:
            elapsed = 0
        self.last_target_ms = now_ms
        self.pan.goal = None
        self.tilt.goal = None
        self._enter(STATE_TRACKING, now_ms, "face")
        elapsed = min(elapsed, MAX_STEP_MS)
        a = self.pan.track_step(x, elapsed)
        b = self.tilt.track_step(y, elapsed)
        return a or b

    def start_test(self, now_ms, timeout_ms=60000):
        self.test_until = ticks_add(now_ms, timeout_ms)
        self._enter(STATE_TEST, now_ms, "test")

    def end_test(self, now_ms):
        self.test_until = None
        self.sweep = []
        for axis in self.axes.values():
            axis.goal = None
        self.last_target_ms = None
        self._enter(STATE_HOLD, now_ms, "test end")

    def tick(self, now_ms):
        """Advance timers and slew moves; returns True if an angle changed."""
        elapsed = min(ticks_diff(now_ms, self.last_tick_ms), MAX_STEP_MS)
        self.last_tick_ms = now_ms

        if self.link_up and self.last_packet_ms is not None and \
                ticks_diff(now_ms, self.last_packet_ms) >= LINK_TIMEOUT_MS:
            self.link_up = False
            self.events.append("link lost")

        state = self.state
        if state == STATE_TEST:
            if self.test_until is not None and ticks_diff(now_ms, self.test_until) >= 0:
                self.end_test(now_ms)
            elif self.sweep and self.pan.at_goal() and self.tilt.at_goal():
                name, angle = self.sweep.pop(0)
                self.axes[name].move_to(angle)
        elif state == STATE_TRACKING:
            if ticks_diff(now_ms, self.last_target_ms) >= TARGET_STALE_MS:
                self._enter(STATE_HOLD, now_ms, "no face" if self.link_up else "link lost")
        elif state == STATE_HOLD:
            if ticks_diff(now_ms, self.state_since) >= RETURN_AFTER_MS:
                self.pan.move_to(self.pan.center)
                self.tilt.move_to(self.tilt.center)
                self._enter(STATE_RETURN, now_ms)
        elif state == STATE_RETURN:
            if self.pan.at_goal() and self.tilt.at_goal():
                self._enter(STATE_IDLE, now_ms, "centered")
        elif state == STATE_IDLE:
            if RELAX_AFTER_MS > 0 and ticks_diff(now_ms, self.state_since) >= RELAX_AFTER_MS:
                self._enter(STATE_RELAXED, now_ms)

        a = self.pan.slew_step(elapsed)
        b = self.tilt.slew_step(elapsed)
        return a or b


def merge_calibration(defaults, saved):
    """Overlay saved calibration on defaults; bad entries are ignored."""
    merged = {}
    errors = []
    for name in defaults:
        config = dict(defaults[name])
        override = saved.get(name) if isinstance(saved, dict) else None
        if isinstance(override, dict):
            for key in config:
                if key in override and key != "gpio":
                    try:
                        config[key] = _finite(override[key])
                    except (TypeError, ValueError):
                        errors.append("%s.%s" % (name, key))
        try:
            Axis(name, config)
        except (ValueError, KeyError, TypeError):
            errors.append(name)
            config = dict(defaults[name])
        merged[name] = config
    return merged, errors


HELP = (
    "commands: status | ping | cal | end | center | pan <deg> | tilt <deg> | "
    "sweep pan|tilt | fan <seconds> | set <pan|tilt> <key> <value> | "
    "save | reset-cal | help    (keys: min center max direction "
    "pulse_0_us pulse_180_us trim_us)"
)


# =====================================================================
# Hardware layer.
# =====================================================================

class ServoOutput:
    def __init__(self, axis):
        self.axis = axis
        self.pwm = None

    def attach(self):
        if self.pwm is None:
            self.pwm = PWM(Pin(self.axis.gpio))
            self.pwm.freq(SERVO_PWM_HZ)
        self.write()

    def write(self):
        if self.pwm is not None:
            self.pwm.duty_ns(int(self.axis.pulse_us() * 1000))

    def write_raw_us(self, pulse_us):
        if self.pwm is not None:
            pulse_us = _clamp(pulse_us, PULSE_ABS_MIN_US, PULSE_ABS_MAX_US)
            self.pwm.duty_ns(int(pulse_us * 1000))

    def detach(self):
        if self.pwm is not None:
            try:
                self.pwm.duty_ns(0)
                self.pwm.deinit()
            finally:
                self.pwm = None


def watchdog_disable():
    """Stop the RP2040 hardware watchdog (WATCHDOG CTRL.ENABLE, bit 30).

    MicroPython's WDT cannot be stopped through its API.  Without this,
    pressing Stop in Thonny would reset the Pico a few seconds later,
    possibly in the middle of a file upload.  Same as the Pico SDK's
    watchdog_disable(): write the bit to the CTRL register's atomic
    clear alias (WATCHDOG_BASE 0x40058000 + 0x3000).
    """
    if ON_PICO:
        machine.mem32[WATCHDOG_CTRL_CLR] = WATCHDOG_CTRL_ENABLE


def load_calibration():
    try:
        import json
        with open(CALIBRATION_FILE) as handle:
            return json.load(handle), None
    except OSError:
        return {}, None
    except ValueError as error:
        return {}, "calibration.json unreadable: %s" % error


def save_calibration(axes):
    import json
    data = {}
    for name, axis in axes.items():
        data[name] = axis.config()
    tmp = CALIBRATION_FILE + ".tmp"
    with open(tmp, "w") as handle:
        json.dump(data, handle)
    import os
    try:
        os.remove(CALIBRATION_FILE)
    except OSError:
        pass
    os.rename(tmp, CALIBRATION_FILE)


class Firmware:
    def __init__(self, usb=True):
        now = ticks_ms()
        self.boot_ms = now
        # 1) Fan output OFF before anything else can fail.
        self.fan_off_level = 1 - FAN_ACTIVE_LEVEL
        self.fan = Pin(FAN_GPIO, Pin.OUT, value=self.fan_off_level)
        self.fan_on = False
        self.fan_signal = Pin(FAN_SIGNAL_GPIO, Pin.IN, Pin.PULL_DOWN)
        self.heartbeat = FanHeartbeat(self.fan_signal.value(), now)

        saved, error = load_calibration()
        configs, bad = merge_calibration(SERVO_DEFAULTS, saved)
        pan = Axis("pan", configs["pan"])
        tilt = Axis("tilt", configs["tilt"])
        self.controller = Controller(pan, tilt, now)
        self.outputs = {"pan": ServoOutput(pan), "tilt": ServoOutput(tilt)}

        self.uart = None
        self.uart_errors = 0
        self.reader = LineReader()
        self.usb_reader = LineReader(max_length=80, partial_timeout_ms=600000)
        self.usb_poll = None
        self.stats = {"rx_ok": 0, "rx_bad": 0, "targets": 0, "uart_reinit": 0}
        self.wdt = None
        self.open_uart()
        if usb:
            self.open_usb()
        self.log("H2WAKE Pico firmware %s (protocol %d)" % (FIRMWARE_VERSION, PROTOCOL_VERSION))
        if error:
            self.log(error)
        if bad:
            self.log("calibration ignored for: %s" % ", ".join(bad))

    # ---- I/O ---------------------------------------------------------
    def open_uart(self):
        if self.uart is not None:
            try:
                self.uart.deinit()
            except Exception:
                pass
        self.uart = UART(
            UART_ID, baudrate=UART_BAUD, bits=8, parity=None, stop=1,
            tx=Pin(UART_TX_GPIO), rx=Pin(UART_RX_GPIO), timeout=0, rxbuf=512,
        )
        self.uart_errors = 0

    def open_usb(self):
        try:
            import select
            self.usb_poll = select.poll()
            self.usb_poll.register(sys.stdin, select.POLLIN)
        except Exception:
            self.usb_poll = None

    def log(self, text):
        print("[H2WAKE-PICO] " + text)
        self.send("LOG " + text)

    def send(self, payload, channel="uart"):
        if channel == "usb":
            print(payload)
            return
        try:
            self.uart.write(frame(payload))
        except Exception:
            self.uart_errors += 1

    def read_uart(self, now):
        try:
            count = self.uart.any()
            data = self.uart.read(min(count, 256)) if count else None
            self.uart_errors = 0
        except Exception:
            self.uart_errors += 1
            if self.uart_errors >= UART_REINIT_AFTER_ERRORS:
                self.stats["uart_reinit"] += 1
                self.open_uart()
                self.log("UART re-initialised")
            return
        for line in self.reader.feed(data or b"", now):
            payload = unframe(line, require_checksum=True)
            if payload is None:
                self.stats["rx_bad"] += 1
                continue
            self.stats["rx_ok"] += 1
            self.handle_payload(payload, now, "uart")

    def read_usb(self, now):
        if self.usb_poll is None:
            return
        try:
            while self.usb_poll.poll(0):
                char = sys.stdin.read(1)
                if not char:
                    break
                for line in self.usb_reader.feed(char, now):
                    payload = unframe(line, require_checksum=False)
                    if payload:
                        self.handle_payload(payload, now, "usb")
        except Exception:
            self.usb_poll = None

    # ---- protocol ----------------------------------------------------
    def handle_payload(self, payload, now, channel):
        ctrl = self.controller
        if channel == "uart":
            ctrl.on_packet(now)
        kind = payload[:1]
        if payload == "N":
            return
        if kind == "T" and payload[1:2] == " ":
            target = parse_target(payload)
            if target is None:
                self.stats["rx_bad"] += 1
                return
            self.stats["targets"] += 1
            if ctrl.on_target(target[0], target[1], now):
                self.write_servos()
            return
        if payload in ("P", "ping"):
            self.send("PONG fw=%s proto=%d state=%s" % (
                FIRMWARE_VERSION, PROTOCOL_VERSION, ctrl.state), channel)
            return
        if payload in ("S", "status"):
            self.send(self.status_line(now), channel)
            return
        if kind == "X" and payload[1:2] == " ":
            payload = payload[2:]
        try:
            reply = self.handle_command(payload.split(), now)
        except (ValueError, IndexError, KeyError) as error:
            reply = "ERR %s" % error
        self.send(reply, channel)

    def status_line(self, now):
        ctrl = self.controller
        return ("STAT fw=%s state=%s link=%d pan=%.1f tilt=%.1f fan=%d sig=%d "
                "rx_ok=%d rx_bad=%d drop=%d targets=%d uart_reinit=%d up=%d" % (
                    FIRMWARE_VERSION, ctrl.state, 1 if ctrl.link_up else 0,
                    ctrl.pan.angle, ctrl.tilt.angle, 1 if self.fan_on else 0,
                    self.fan_signal.value(), self.stats["rx_ok"], self.stats["rx_bad"],
                    self.reader.dropped, self.stats["targets"],
                    self.stats["uart_reinit"], ticks_diff(now, self.boot_ms) // 1000))

    def handle_command(self, words, now):
        ctrl = self.controller
        if not words:
            return "ERR empty"
        cmd = words[0].lower()
        if cmd == "help":
            return "OK " + HELP
        if cmd in ("cal", "test"):
            ctrl.start_test(now, timeout_ms=600000 if cmd == "cal" else 60000)
            self.ensure_attached()
            return "OK test mode (tracking paused). 'end' to resume"
        if cmd == "end":
            ctrl.end_test(now)
            return "OK tracking resumed"
        if cmd == "fan":
            seconds = _finite(words[1], "seconds") if len(words) > 1 else 2
            self.heartbeat.force(now, seconds * 1000)
            return "OK fan forced on for %.1fs (max %ds)" % (
                min(seconds, FAN_TEST_MAX_MS / 1000), FAN_TEST_MAX_MS // 1000)
        if cmd == "center":
            ctrl.start_test(now)
            self.ensure_attached()
            ctrl.pan.move_to(ctrl.pan.center)
            ctrl.tilt.move_to(ctrl.tilt.center)
            return "OK centering"
        if cmd in ("pan", "tilt"):
            axis = ctrl.axes[cmd]
            angle = _finite(words[1], "angle")
            ctrl.start_test(now)
            self.ensure_attached()
            axis.move_to(angle)
            return "OK %s -> %.1f (limits %.0f..%.0f)" % (cmd, axis.goal, axis.minimum, axis.maximum)
        if cmd == "sweep":
            name = words[1]
            axis = ctrl.axes[name]
            ctrl.start_test(now)
            self.ensure_attached()
            ctrl.sweep = [(name, axis.minimum), (name, axis.maximum), (name, axis.center)]
            return "OK sweeping %s %.0f -> %.0f -> %.0f" % (name, axis.minimum, axis.maximum, axis.center)
        if cmd == "us":
            # Raw pulse for finding the mechanical limits; calibration only.
            if ctrl.state != STATE_TEST:
                return "ERR enter 'cal' first"
            self.outputs[words[1]].write_raw_us(_finite(words[2], "pulse"))
            return "OK %s raw pulse %sus (not saved)" % (words[1], words[2])
        if cmd == "set":
            name, key, value = words[1], words[2], _finite(words[3], "value")
            axis = ctrl.axes[name]
            config = axis.config()
            if key not in config or key == "gpio":
                return "ERR unknown key %s" % key
            config[key] = value
            axis.configure(config)
            self.write_servos()
            return "OK %s.%s=%s (run 'save' to keep)" % (name, key, value)
        if cmd == "save":
            save_calibration(ctrl.axes)
            return "OK saved to %s" % CALIBRATION_FILE
        if cmd == "reset-cal":
            import os
            try:
                os.remove(CALIBRATION_FILE)
            except OSError:
                pass
            for name, axis in ctrl.axes.items():
                axis.configure(SERVO_DEFAULTS[name])
            self.write_servos()
            return "OK calibration reset to defaults"
        if cmd == "show":
            return "OK pan=%s tilt=%s" % (ctrl.pan.config(), ctrl.tilt.config())
        return "ERR unknown command %s ('help')" % cmd

    # ---- outputs -----------------------------------------------------
    def ensure_attached(self):
        for out in self.outputs.values():
            if out.pwm is None:
                out.attach()

    def write_servos(self):
        for out in self.outputs.values():
            out.write()

    def set_fan(self, on):
        if on != self.fan_on:
            self.fan_on = on
            self.log("fan %s" % ("ON" if on else "OFF"))
        self.fan.value(FAN_ACTIVE_LEVEL if on else self.fan_off_level)

    def safe_shutdown(self):
        try:
            self.fan.value(self.fan_off_level)
        finally:
            for out in self.outputs.values():
                try:
                    out.detach()
                except Exception:
                    pass

    # ---- main loop ---------------------------------------------------
    def wait(self, ms):
        """Sleep while still servicing the fan and the watchdog."""
        end = ticks_add(ticks_ms(), ms)
        while ticks_diff(end, ticks_ms()) > 0:
            now = ticks_ms()
            self.set_fan(self.heartbeat.update(self.fan_signal.value(), now))
            self.feed()
            sleep_ms(10)

    def feed(self):
        if self.wdt is not None:
            self.wdt.feed()

    def start(self):
        self.wait(BOOT_DELAY_MS)
        if WATCHDOG_ENABLED:
            self.wdt = machine.WDT(timeout=WATCHDOG_MS)
        names = ("pan", "tilt")
        for index, name in enumerate(names):
            axis = self.controller.axes[name]
            axis.angle = axis.center
            self.outputs[name].attach()
            if index + 1 < len(names):
                self.wait(ATTACH_GAP_MS)
        self.controller.attached(ticks_ms())
        self.log("servos attached at center; ready")

    def loop_once(self):
        ctrl = self.controller
        now = ticks_ms()
        self.feed()
        self.set_fan(self.heartbeat.update(self.fan_signal.value(), now))
        self.read_uart(now)
        self.read_usb(now)
        if ctrl.tick(now):
            self.write_servos()
        if ctrl.state == STATE_RELAXED:
            for out in self.outputs.values():
                out.detach()
        elif self.outputs["pan"].pwm is None and ctrl.state != STATE_BOOT:
            self.ensure_attached()
        while ctrl.events:
            self.log(ctrl.events.pop(0))

    def run(self):
        self.start()
        while True:
            self.loop_once()
            sleep_ms(LOOP_SLEEP_MS)


def main():
    firmware = None
    try:
        firmware = Firmware()
        firmware.run()
    except KeyboardInterrupt:
        # Stopped from Thonny/mpremote: stay stopped, fan off, servos limp.
        watchdog_disable()
        if firmware is not None:
            firmware.safe_shutdown()
        print("[H2WAKE-PICO] stopped by user; fan off, servos released")
    except Exception as error:
        if firmware is not None:
            firmware.safe_shutdown()
        print("[H2WAKE-PICO] fatal error, resetting:", repr(error))
        try:
            sys.print_exception(error)
        except AttributeError:
            pass
        sleep_ms(RESTART_DELAY_MS)
        machine.reset()


if __name__ == "__main__":
    if not ON_PICO:
        print("pico/main.py is the Pico H firmware. On the Raspberry Pi run the "
              "repo-root main.py instead (see docs/DEPLOYMENT_GUIDE.md).")
        sys.exit(2)
    main()
