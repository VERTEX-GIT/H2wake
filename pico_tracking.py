"""Send the unmirrored face position to Pico H over GPIO UART."""

import sys
import time

UART_BAUD = 115200
SEND_INTERVAL = 0.07


class PicoTracker:
    def __init__(self, port):
        try:
            import serial
        except ImportError as error:
            raise RuntimeError("Install pyserial to use --pico-port.") from error

        self.serial_error = serial.SerialException
        self.port = serial.Serial(port, baudrate=UART_BAUD, write_timeout=0)
        self.next_send = 0.0
        print(f"[H2WAKE] Pico tracking port: {port}", flush=True)

    def send(self, x_error, y_error):
        now = time.monotonic()
        if not self.port.is_open or now < self.next_send:
            return
        self.next_send = now + SEND_INTERVAL

        x = round(max(-1.0, min(1.0, x_error)) * 1000)
        y = round(max(-1.0, min(1.0, y_error)) * 1000)
        try:
            self.port.write(f"\nT {x} {y}\n".encode("ascii"))
        except self.serial_error as error:
            self.close()
            print(f"[H2WAKE] Pico tracking link closed: {error}", file=sys.stderr)

    def close(self):
        self.port.close()

