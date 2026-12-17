from machine import Pin, PWM

PWM_HZ = 50
PULSE_MIN_US = 1000
PULSE_MAX_US = 2000
DEAD_ZONE = 90
MAX_SPEED = 28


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
