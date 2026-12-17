"""Send current face position, drowsiness state and session count over UART."""

import sys
import time

UART_BAUD = 115200
SEND_INTERVAL = 0.07
NO_FACE = 2000
STATE_CODES = {
    "NO FACE": "N",
    "INVALID EAR": "I",
    "ONE EYE CLOSED": "O",
    "EYES CLOSED": "C",
    "AWAKE": "A",
    "DROWSY": "D",
    "STOPPED": "S",
}


class PicoTracker:
    def __init__(self, port):
        try:
            import serial
        except ImportError as error:
            raise RuntimeError("Install pyserial to use --pico-port.") from error

        self.serial_error = serial.SerialException
        self.port = serial.Serial(port, baudrate=UART_BAUD, write_timeout=0)
        self.next_send = 0.0
        self.last_status = None
        print(f"[H2WAKE] Pico UART: {port}", flush=True)

    def send(self, status, face_position, episodes):
        if not self.port.is_open:
            return
        now = time.monotonic()
        if status == self.last_status and now < self.next_send:
            return
        self.next_send = now + SEND_INTERVAL

        if face_position is None:
            x = y = NO_FACE
        else:
            x, y = (round(max(-1.0, min(1.0, axis)) * 1000) for axis in face_position)
        packet = f"\nH {STATE_CODES[status]} {x} {y} {episodes}\n".encode("ascii")
        try:
            if self.port.write(packet) == len(packet):
                self.last_status = status
        except (OSError, self.serial_error) as error:
            self.close()
            print(f"[H2WAKE] Pico UART closed: {error}", file=sys.stderr)

    def close(self):
        self.port.close()

