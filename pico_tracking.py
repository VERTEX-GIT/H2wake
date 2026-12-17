"""Raspberry Pi side of the Pico H UART link (face position for pan/tilt).

Runs on the Pi.  The fan heartbeat is a separate GPIO line (fan_signal.py)
and does not depend on this link.

* Never blocks the camera loop: non-blocking writes, non-blocking reads.
* Survives a missing/unplugged port: retries the open every few seconds.
* Sends ``N`` while no face is visible so the Pico can tell "no face" from
  "link lost", and pings the Pico to show whether replies come back
  (replies need the optional Pico GP0 -> Pi GPIO15 wire).
"""

from __future__ import annotations

import logging
import time
from typing import Callable

from uart_protocol import PROTOCOL_VERSION, LineReader, frame, parse_fields, target_payload, unframe

UART_BAUD = 115200
SEND_INTERVAL = 0.07       # seconds between position packets (unchanged)
RECONNECT_INTERVAL = 2.0
PING_INTERVAL = 2.0
REPLY_TIMEOUT = 5.0        # no PONG for this long -> "NO REPLY"

LINK_OFF = "OFF"
LINK_OFFLINE = "OFFLINE"
LINK_NO_REPLY = "NO REPLY"
LINK_OK = "OK"


def default_serial_factory(port: str):
    try:
        import serial
    except ImportError as error:
        raise RuntimeError(
            "pyserial is missing. Install it with: sudo apt install python3-serial"
        ) from error
    kwargs = dict(baudrate=UART_BAUD, bytesize=8, parity="N", stopbits=1,
                  timeout=0, write_timeout=0)
    try:
        return serial.Serial(port, exclusive=True, **kwargs)
    except (TypeError, ValueError):  # platforms without exclusive locking
        return serial.Serial(port, **kwargs)


class PicoTracker:
    def __init__(self, port: str, serial_factory: Callable | None = None,
                 clock: Callable[[], float] = time.monotonic,
                 logger: logging.Logger | None = None):
        self.port_name = port
        self.serial_factory = serial_factory or default_serial_factory
        self.clock = clock
        self.log = logger or logging.getLogger("h2wake.pico")
        self.port = None
        self.reader = LineReader()
        self.next_send = 0.0
        self.next_reconnect = 0.0
        self.next_ping = 0.0
        self.last_reply: float | None = None
        self.firmware: str | None = None
        self.pico_state: str | None = None
        self.last_error: str | None = None
        self.stats = {"sent": 0, "dropped": 0, "errors": 0, "reconnects": 0,
                      "rx_lines": 0, "rx_bad": 0}
        self.connect()

    # ---- connection --------------------------------------------------
    def connect(self) -> bool:
        now = self.clock()
        try:
            self.port = self.serial_factory(self.port_name)
        except Exception as error:  # SerialException, OSError, PermissionError
            self.port = None
            self.next_reconnect = now + RECONNECT_INTERVAL
            message = str(error)
            if message != self.last_error:
                self.log.error("Pico UART %s unavailable: %s (retrying every %.0fs)",
                               self.port_name, message, RECONNECT_INTERVAL)
                self.last_error = message
            return False
        if self.stats["sent"] or self.last_error:
            self.stats["reconnects"] += 1
        self.last_error = None
        self.reader = LineReader()
        self.next_ping = now
        self.log.info("Pico UART open: %s @ %d 8N1", self.port_name, UART_BAUD)
        return True

    def _drop(self, error: Exception) -> None:
        self.stats["errors"] += 1
        self.log.error("Pico UART error on %s: %s -> reconnecting", self.port_name, error)
        self.last_error = str(error)
        self.close()
        self.next_reconnect = self.clock() + RECONNECT_INTERVAL

    def close(self) -> None:
        port, self.port = self.port, None
        if port is not None:
            try:
                port.close()
            except Exception:
                pass

    # ---- sending -----------------------------------------------------
    def _write(self, payload: str) -> bool:
        if self.port is None:
            return False
        try:
            self.port.write(frame(payload))
        except Exception as error:
            if type(error).__name__ == "SerialTimeoutException":
                # Output buffer full: drop this packet, the next one resyncs.
                self.stats["dropped"] += 1
                return False
            self._drop(error)
            return False
        self.stats["sent"] += 1
        return True

    def _due(self) -> bool:
        now = self.clock()
        if now < self.next_send:
            return False
        self.next_send = now + SEND_INTERVAL
        return True

    def send_target(self, x_error: float, y_error: float) -> None:
        """x/y in -1..1, unmirrored camera coordinates (rate limited)."""
        self.poll()
        if self._due():
            self._write(target_payload(x_error, y_error))

    send = send_target  # backwards-compatible name

    def send_no_face(self, force: bool = False) -> None:
        self.poll()
        if force or self._due():
            self._write("N")

    def request(self, payload: str) -> None:
        """Send a command (e.g. 'S', 'X fan 2') immediately."""
        self.poll()
        self._write(payload)

    # ---- receiving ---------------------------------------------------
    def poll(self) -> list[str]:
        """Reconnect if needed, ping, and read replies.  Returns payloads."""
        now = self.clock()
        if self.port is None:
            if now >= self.next_reconnect:
                self.connect()
            if self.port is None:
                return []
        if now >= self.next_ping:
            self.next_ping = now + PING_INTERVAL
            self._write("P")
            if self.port is None:
                return []
        try:
            waiting = self.port.in_waiting
            data = self.port.read(waiting) if waiting else b""
        except Exception as error:
            self._drop(error)
            return []
        payloads = []
        for line in self.reader.feed(data, now):
            payload = unframe(line)
            if payload is None:
                self.stats["rx_bad"] += 1
                continue
            self.stats["rx_lines"] += 1
            self.last_reply = now
            payloads.append(payload)
            self._handle(payload)
        return payloads

    def _handle(self, payload: str) -> None:
        kind, fields = parse_fields(payload)
        if kind == "PONG":
            firmware = fields.get("fw")
            if firmware != self.firmware:
                self.firmware = firmware
                self.log.info("Pico firmware %s replied (protocol %s)", firmware, fields.get("proto"))
                if fields.get("proto") != str(PROTOCOL_VERSION):
                    self.log.warning("Pico protocol %s != Pi protocol %d: upload the current pico/main.py",
                                     fields.get("proto"), PROTOCOL_VERSION)
            self.pico_state = fields.get("state")
        elif kind == "LOG":
            self.log.info("[PICO] %s", payload[4:])
        elif kind == "STAT":
            self.pico_state = fields.get("state", self.pico_state)

    @property
    def link_status(self) -> str:
        if self.port is None:
            return LINK_OFFLINE
        if self.last_reply is None or self.clock() - self.last_reply > REPLY_TIMEOUT:
            return LINK_NO_REPLY
        return LINK_OK

    def describe(self) -> str:
        status = self.link_status
        if status == LINK_OK:
            return f"OK {self.pico_state or ''}".strip()
        if status == LINK_NO_REPLY:
            return "TX ONLY / NO REPLY"
        return status
