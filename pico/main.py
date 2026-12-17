"""Core 0 owns UART, fan and servos. Core 1 owns the OLED."""

import _thread
from machine import Pin, UART
from time import sleep_ms, ticks_diff, ticks_ms

from servo_axis import Axis

UART_BAUD = 115200
PAN_GPIO = 14
TILT_GPIO = 15
FAN_GPIO = 17
FAN_ACTIVE_LEVEL = 1
PAN_DIRECTION = 1
TILT_DIRECTION = 1
PAN_LIMITS = (60, 90, 120)
TILT_LIMITS = (65, 90, 115)

LINK_TIMEOUT_MS = 1200
MIN_UPDATE_MS = 30
MAX_LINE = 48
NO_FACE = 2000

STATES = {
    b"N": "NO FACE", b"I": "CHECK EYES", b"O": "ONE EYE",
    b"C": "EYES CLOSED", b"A": "AWAKE", b"D": "DROWSY", b"S": "STOPPED",
}


def parse_packet(line):
    parts = line.split()
    if len(parts) != 5 or parts[0] != b"H" or parts[1] not in STATES:
        return None
    try:
        x, y, count = int(parts[2]), int(parts[3]), int(parts[4])
    except ValueError:
        return None
    if not 0 <= count <= 999999999:
        return None

    code = parts[1]
    if code in (b"N", b"S"):
        if x != NO_FACE or y != NO_FACE:
            return None
        return STATES[code], None, count
    if -1000 <= x <= 1000 and -1000 <= y <= 1000:
        return STATES[code], (x, y), count
    return None


class PacketReader:
    def __init__(self):
        self.line = bytearray()
        self.too_long = False

    def feed(self, data):
        latest = None
        for byte in data:
            if byte in (10, 13):
                if self.line and not self.too_long:
                    packet = parse_packet(bytes(self.line))
                    if packet is not None:
                        latest = packet
                self.line = bytearray()
                self.too_long = False
            elif not self.too_long:
                if len(self.line) == MAX_LINE:
                    self.too_long = True
                else:
                    self.line.append(byte)
        return latest


def main():
    fan = Pin(FAN_GPIO, Pin.OUT, value=1 - FAN_ACTIVE_LEVEL)
    pan = Axis(PAN_GPIO, PAN_DIRECTION, PAN_LIMITS)
    tilt = Axis(TILT_GPIO, TILT_DIRECTION, TILT_LIMITS)
    lock = _thread.allocate_lock()
    snapshot = ("WAIT", "STARTING", 0, False, False)
    running = True
    stopped = False
    worker_started = False

    def read_display_state():
        with lock:
            return snapshot if running else None

    def display_worker():
        nonlocal stopped
        try:
            from oled_status import run_display

            run_display(read_display_state)
        except (ImportError, ValueError) as error:
            print("[H2WAKE] OLED unavailable:", error)
        finally:
            with lock:
                stopped = True

    try:
        try:
            _thread.start_new_thread(display_worker, ())
            worker_started = True
        except (OSError, RuntimeError) as error:
            print("[H2WAKE] Cannot start OLED core:", error)

        uart = UART(
            0, baudrate=UART_BAUD, bits=8, parity=None, stop=1,
            tx=Pin(0), rx=Pin(1), timeout=0, timeout_char=0,
        )
        reader = PacketReader()
        last_packet = None
        last_move = None
        count = 0
        fan_on = False
        while True:
            data = uart.read(48) if uart.any() else None
            now = ticks_ms()
            packet = reader.feed(data) if data else None
            if packet is not None:
                state, face, count = packet
                last_packet = now
                next_fan = state == "DROWSY"
                if next_fan != fan_on:
                    fan.value(FAN_ACTIVE_LEVEL if next_fan else 1 - FAN_ACTIVE_LEVEL)
                    fan_on = next_fan
                if face is not None:
                    elapsed = 0 if last_move is None else ticks_diff(now, last_move)
                    if last_move is None or elapsed >= MIN_UPDATE_MS:
                        pan.move(face[0], min(elapsed, 100))
                        tilt.move(face[1], min(elapsed, 100))
                        last_move = now
                else:
                    last_move = None

                next_snapshot = ("ONLINE", state, count, face is not None, fan_on)
                if next_snapshot != snapshot:
                    with lock:
                        snapshot = next_snapshot

            elif last_packet is not None and ticks_diff(now, last_packet) >= LINK_TIMEOUT_MS:
                last_packet = None
                last_move = None
                if fan_on:
                    fan.value(1 - FAN_ACTIVE_LEVEL)
                    fan_on = False
                with lock:
                    snapshot = ("LOST", "NO SIGNAL", count, False, False)

            sleep_ms(2)
    finally:
        fan.value(1 - FAN_ACTIVE_LEVEL)
        with lock:
            running = False
        pan.close()
        tilt.close()
        if worker_started:
            started = ticks_ms()
            while ticks_diff(ticks_ms(), started) < 300:
                with lock:
                    if stopped:
                        break
                sleep_ms(10)


if __name__ == "__main__":
    main()

