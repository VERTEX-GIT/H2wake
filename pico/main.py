"""MicroPython program for Pico H: pan/tilt servos and fan input."""

from machine import Pin, PWM, UART
from time import sleep_ms, ticks_diff, ticks_ms

UART_BAUD = 115200
UART_TX_GPIO = 0
UART_RX_GPIO = 1

PAN_GPIO = 14
TILT_GPIO = 15

# Change the sign of an axis if the mounting moves away from the face.
PAN_DIRECTION = 1
TILT_DIRECTION = 1
PAN_LIMITS = (60, 90, 120)
TILT_LIMITS = (65, 90, 115)

PWM_HZ = 50
PULSE_MIN_US = 1000
PULSE_MAX_US = 2000
DEAD_ZONE = 90
MAX_SPEED = 28  # Nominal degrees per second.
MIN_UPDATE_MS = 30
SIGNAL_GPIO = 16
FAN_GPIO = 17
FAN_ACTIVE_LEVEL = 1
FAN_TIMEOUT_MS = 1200
MAX_COMMAND_LENGTH = 20


class Axis:
    def __init__(self, gpio, direction, limits):
        self.gpio = gpio
        self.direction = direction
        self.minimum, self.angle, self.maximum = limits
        self.pwm = None

    def pulse_ns(self):
        pulse_us = PULSE_MIN_US + (PULSE_MAX_US - PULSE_MIN_US) * self.angle / 180
        return round(pulse_us * 1000)

    def move(self, offset, elapsed_ms):
        if self.pwm is None:
            self.pwm = PWM(Pin(self.gpio), freq=PWM_HZ, duty_ns=self.pulse_ns())
        if abs(offset) <= DEAD_ZONE or elapsed_ms == 0:
            return

        magnitude = (abs(offset) - DEAD_ZONE) / (1000 - DEAD_ZONE)
        direction = self.direction if offset > 0 else -self.direction
        step = direction * magnitude * MAX_SPEED * elapsed_ms / 1000
        angle = max(self.minimum, min(self.maximum, self.angle + step))
        if angle != self.angle:
            self.angle = angle
            self.pwm.duty_ns(self.pulse_ns())

    def close(self):
        if self.pwm is not None:
            self.pwm.deinit()


def parse_target(line):
    parts = line.split()
    if len(parts) != 3 or parts[0] != "T":
        return None
    try:
        x, y = int(parts[1]), int(parts[2])
    except ValueError:
        return None
    if -1000 <= x <= 1000 and -1000 <= y <= 1000:
        return x, y
    return None


def main():
    fan_off_level = 1 - FAN_ACTIVE_LEVEL
    fan = Pin(FAN_GPIO, Pin.OUT, value=fan_off_level)
    pan = Axis(PAN_GPIO, PAN_DIRECTION, PAN_LIMITS)
    tilt = Axis(TILT_GPIO, TILT_DIRECTION, TILT_LIMITS)
    try:
        fan_signal = Pin(SIGNAL_GPIO, Pin.IN, Pin.PULL_DOWN)
        previous_level = fan_signal.value()
        last_rise = None
        last_target = None
        uart = UART(
            0, baudrate=UART_BAUD, bits=8, parity=None, stop=1,
            tx=Pin(UART_TX_GPIO), rx=Pin(UART_RX_GPIO), timeout=0,
        )
        line = ""
        overflow = False
        while True:
            now = ticks_ms()
            level = fan_signal.value()
            if level and not previous_level:
                last_rise = now
                fan.value(FAN_ACTIVE_LEVEL)
            previous_level = level
            if last_rise is not None and ticks_diff(now, last_rise) >= FAN_TIMEOUT_MS:
                fan.value(fan_off_level)
                last_rise = None

            data = uart.read(1) if uart.any() else None
            if not data:
                sleep_ms(2)
                continue
            char = chr(data[0])
            if char in ("\r", "\n"):
                target = None if overflow else parse_target(line)
                line = ""
                overflow = False
                if target is not None:
                    elapsed = 0 if last_target is None else ticks_diff(now, last_target)
                    if last_target is None or elapsed >= MIN_UPDATE_MS:
                        pan.move(target[0], min(elapsed, 100))
                        tilt.move(target[1], min(elapsed, 100))
                        last_target = now
            elif char and not overflow:
                if len(line) >= MAX_COMMAND_LENGTH:
                    overflow = True
                else:
                    line += char
    finally:
        fan.value(fan_off_level)
        pan.close()
        tilt.close()


if __name__ == "__main__":
    main()

