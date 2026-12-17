"""Line protocol shared by the Pi (this module) and the Pico (pico/main.py).

Every message is one ASCII line: ``<payload>*<XX>\\n`` where XX is the XOR of
all payload characters in upper-case hex (NMEA style).  The Pico firmware
has its own copy of these functions; tests/test_protocol_compat.py checks
that both sides agree.
"""

from __future__ import annotations

PROTOCOL_VERSION = 2
MAX_LINE_LENGTH = 256  # STAT/help/show replies exceed 128 chars
PARTIAL_LINE_TIMEOUT = 0.05  # seconds


def checksum(payload: str) -> str:
    value = 0
    for ch in payload:
        value ^= ord(ch)
    return f"{value:02X}"


def frame(payload: str) -> bytes:
    """Encode a payload.  A leading newline resynchronises the receiver if
    the previous line was cut short."""
    return f"\n{payload}*{checksum(payload)}\n".encode("ascii")


def unframe(line: str, require_checksum: bool = True) -> str | None:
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


def target_payload(x_error: float, y_error: float) -> str:
    """Face offset in -1.0..1.0 per axis -> ``T x y`` in -1000..1000."""
    x = round(max(-1.0, min(1.0, x_error)) * 1000)
    y = round(max(-1.0, min(1.0, y_error)) * 1000)
    return f"T {x} {y}"


def parse_fields(payload: str) -> tuple[str, dict[str, str]]:
    """``PONG fw=2.0.0 state=IDLE`` -> ("PONG", {"fw": "2.0.0", ...})."""
    words = payload.split()
    if not words:
        return "", {}
    fields = {}
    for word in words[1:]:
        key, sep, value = word.partition("=")
        if sep:
            fields[key] = value
    return words[0], fields


class LineReader:
    """Byte stream -> complete printable lines (see pico/main.py LineReader)."""

    def __init__(self, max_length: int = MAX_LINE_LENGTH,
                 partial_timeout: float = PARTIAL_LINE_TIMEOUT):
        self.max_length = max_length
        self.partial_timeout = partial_timeout
        self.buffer: list[str] = []
        self.corrupt = False
        self.last_byte: float | None = None
        self.dropped = 0

    def feed(self, data: bytes, now: float) -> list[str]:
        lines = []
        if (self.last_byte is not None and (self.buffer or self.corrupt)
                and now - self.last_byte > self.partial_timeout):
            self.buffer = []
            self.corrupt = False
            self.dropped += 1
        if data:
            self.last_byte = now
        for byte in data:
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
