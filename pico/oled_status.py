"""128 x 64 I2C OLED and status panel, owned by the secondary core."""

import framebuf
from machine import I2C, Pin
from time import sleep_ms, ticks_diff, ticks_ms

OLED_CONTROLLER = "SSD1309"  # Choose SSD1306 if that is printed on the module.
OLED_ADDRESS = None          # Auto-select 0x3C or 0x3D, or set the address here.
OLED_SDA = 4
OLED_SCL = 5
WIDTH = 128
HEIGHT = 64


class StatusPanel:
    def __init__(self):
        if OLED_CONTROLLER not in ("SSD1309", "SSD1306"):
            raise ValueError("Choose SSD1309 or SSD1306 for OLED_CONTROLLER.")
        self.bus = I2C(0, sda=Pin(OLED_SDA), scl=Pin(OLED_SCL), freq=100000, timeout=25000)
        addresses = self.bus.scan()
        address = OLED_ADDRESS
        if address is None:
            address = next((item for item in (0x3C, 0x3D) if item in addresses), None)
        if address not in addresses:
            raise OSError("I2C OLED not found")
        self.address = address
        self.buffer = bytearray(WIDTH * HEIGHT // 8)
        self.image = framebuf.FrameBuffer(self.buffer, WIDTH, HEIGHT, framebuf.MONO_VLSB)
        self.command(0xAE, 0xD5, 0x80, 0xA8, 0x3F, 0xD3, 0x00, 0x40)
        self.command(0x20, 0x00, 0xA1, 0xC8, 0xDA, 0x12, 0x81, 0x80)
        if OLED_CONTROLLER == "SSD1306":
            self.command(0x8D, 0x14)
        self.command(0xD9, 0x22, 0xDB, 0x34, 0xA4, 0xA6, 0x2E)
        self.flush()
        self.command(0xAF)

    def command(self, *values):
        self.bus.writeto(self.address, bytes((0x00,) + values))

    def flush(self):
        self.command(0x21, 0, WIDTH - 1, 0x22, 0, HEIGHT // 8 - 1)
        self.bus.writevto(self.address, (b"\x40", self.buffer))

    def show(self, snapshot):
        link, state, count, tracking, fan = snapshot
        self.image.fill(0)
        lines = (
            "H2WAKE",
            "UART: " + link,
            state,
            "FAN: " + ("ON" if fan else "OFF"),
            "TRACK: " + ("ON" if tracking else "HOLD"),
            "DROWSY: " + str(count),
        )
        for index, text in enumerate(lines):
            self.image.text(text[:16], 0, index * 10)
        self.flush()


def run_display(read_state):
    panel = None
    displayed = None
    last_attempt = None
    while True:
        current = read_state()
        if current is None:
            return
        if panel is None:
            now = ticks_ms()
            if last_attempt is None or ticks_diff(now, last_attempt) >= 1000:
                last_attempt = now
                try:
                    panel = StatusPanel()
                    displayed = None
                except OSError:
                    pass
        if panel is not None and current != displayed:
            try:
                panel.show(current)
                displayed = current
            except OSError:
                panel = None
        sleep_ms(125)

