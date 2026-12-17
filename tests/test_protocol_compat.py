"""The Pi (uart_protocol.py) and the Pico (pico/main.py) must agree."""

import random
import unittest

import uart_protocol as pi
from tests.helpers import load_firmware

pico = load_firmware()


class CompatibilityTest(unittest.TestCase):
    def test_checksums_match(self):
        rng = random.Random(1)
        for _ in range(500):
            text = "".join(chr(rng.randint(32, 126)) for _ in range(rng.randint(0, 40)))
            self.assertEqual(pi.checksum(text), pico.checksum(text))

    def test_pi_target_packets_decode_on_pico(self):
        reader = pico.LineReader()
        cases = [(0.0, 0.0), (1.0, -1.0), (2.5, -3.0), (0.1234, -0.5678), (-0.0904, 0.0904)]
        stream = b"".join(pi.frame(pi.target_payload(x, y)) for x, y in cases)
        lines = reader.feed(stream, 0)
        targets = [pico.parse_target(pico.unframe(line)) for line in lines]
        self.assertEqual(targets, [(0, 0), (1000, -1000), (1000, -1000), (123, -568), (-90, 90)])

    def test_pico_replies_decode_on_pi(self):
        reader = pi.LineReader()
        stream = (pico.frame("PONG fw=2.0.0 proto=2 state=IDLE") + pico.frame("LOG fan ON")).encode()
        lines = [pi.unframe(line) for line in reader.feed(stream, 0.0)]
        self.assertEqual(lines, ["PONG fw=2.0.0 proto=2 state=IDLE", "LOG fan ON"])
        self.assertEqual(pi.parse_fields(lines[0]), ("PONG", {"fw": "2.0.0", "proto": "2", "state": "IDLE"}))

    def test_protocol_versions_match(self):
        self.assertEqual(pi.PROTOCOL_VERSION, pico.PROTOCOL_VERSION)

    def test_random_corruption_never_yields_a_wrong_target(self):
        """Flip one byte of a valid packet: it is either rejected or unchanged."""
        rng = random.Random(7)
        for _ in range(2000):
            x, y = rng.randint(-1000, 1000), rng.randint(-1000, 1000)
            packet = bytearray(pi.frame(f"T {x} {y}"))
            index = rng.randrange(1, len(packet) - 1)
            packet[index] = rng.randrange(0, 256)
            reader = pico.LineReader()
            for line in reader.feed(bytes(packet), 0):
                payload = pico.unframe(line)
                target = pico.parse_target(payload) if payload else None
                if target is not None:
                    self.assertEqual(target, (x, y), bytes(packet))


if __name__ == "__main__":
    unittest.main()


class PiLineReaderTest(unittest.TestCase):
    def test_long_status_line_is_kept(self):
        reader = pi.LineReader()
        line = "STAT " + "x" * 150
        lines = reader.feed(pi.frame(line), 0.0)
        self.assertEqual(len(lines), 1)
        self.assertEqual(pi.unframe(lines[0]), line)

    def test_stale_corrupt_line_does_not_eat_next_line(self):
        reader = pi.LineReader()
        reader.feed(b"T 1\x01", 0.0)
        self.assertEqual(reader.feed(b"N\n", 1.0), ["N"])
