#!/usr/bin/env python3
"""Talk to the Pico H firmware over the GPIO UART (run on the Pi).

Stop H2WAKE first: only one program can use /dev/serial0 at a time.

Read-only:
  python3 tools/pico_cli.py ping               # is the Pico answering?
  python3 tools/pico_cli.py status             # state, angles, fan, counters
  python3 tools/pico_cli.py link-test          # 50 pings: loss and latency
  python3 tools/pico_cli.py monitor            # print everything the Pico sends
  python3 tools/pico_cli.py show               # current servo calibration
Moves hardware (asks for confirmation unless --yes):
  python3 tools/pico_cli.py center
  python3 tools/pico_cli.py pan 95 | tilt 80
  python3 tools/pico_cli.py sweep pan | sweep tilt
  python3 tools/pico_cli.py fan 2              # fan on for 2 s (max 5)
  python3 tools/pico_cli.py set pan center 92  # calibration (then: save)
  python3 tools/pico_cli.py us pan 1500        # raw pulse (after: cal)
  python3 tools/pico_cli.py cal | end | save | reset-cal
"""

import argparse
import sys
import time

import _path  # noqa: F401
from uart_protocol import LineReader, frame, unframe

MOVING = {"center", "pan", "tilt", "sweep", "fan", "set", "us", "cal", "end", "save", "reset-cal"}
NO_REPLY_HELP = (
    "No reply from the Pico. Check, in order:\n"
    "  1. Pico powered and firmware running (Thonny shows [H2WAKE-PICO] lines)\n"
    "  2. Wire Pico GP0 (pin 1) -> Pi GPIO15 RXD (pin 10)  [needed for replies]\n"
    "  3. Wire Pi GPIO14 TXD (pin 8) -> Pico GP1 (pin 2), and a shared GND\n"
    "  4. Serial port enabled, serial console disabled: python3 tools/check_env.py\n"
    "  5. H2WAKE (main.py) is not running at the same time"
)


def open_port(name):
    import serial

    try:
        return serial.Serial(name, 115200, timeout=0, write_timeout=1, exclusive=True)
    except serial.SerialException as error:
        sys.exit(f"[FAIL] cannot open {name}: {error}\n"
                 "       Is H2WAKE running? Stop it first (Q in the window, or "
                 "systemctl --user stop h2wake / close the terminal).")


def exchange(port, payload, wait, expect=None, echo=True):
    reader = LineReader()
    port.reset_input_buffer()
    port.write(frame(payload))
    deadline = time.monotonic() + wait
    replies = []
    while time.monotonic() < deadline:
        data = port.read(port.in_waiting or 1)
        for line in reader.feed(data, time.monotonic()):
            text = unframe(line)
            if text is None:
                if echo:
                    print(f"  (bad line ignored: {line!r})")
                continue
            if echo and not text.startswith("LOG"):
                print(f"  <- {text}")
            elif echo:
                print(f"  .. {text}")
            replies.append(text)
            if expect and text.startswith(expect):
                return replies
        if not data:
            time.sleep(0.005)
    return replies


def confirm(args, text):
    if args.yes:
        return True
    answer = input(f"{text} -- servos/fan will move. Continue? [y/N] ").strip().lower()
    return answer in ("y", "yes")


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("command")
    parser.add_argument("args", nargs="*")
    parser.add_argument("--port", default="/dev/serial0")
    parser.add_argument("--yes", action="store_true", help="do not ask before moving")
    parser.add_argument("--seconds", type=float, default=10, help="monitor duration")
    args = parser.parse_args()
    cmd = args.command.lower()

    if cmd in MOVING and not confirm(args, f"'{cmd} {' '.join(args.args)}'"):
        print("cancelled")
        return 1

    port = open_port(args.port)
    with port:
        if cmd == "ping":
            replies = exchange(port, "P", 1.0, expect="PONG")
            if not any(r.startswith("PONG") for r in replies):
                print(NO_REPLY_HELP)
                return 1
            print("[OK] Pico firmware answered")
            return 0
        if cmd == "status":
            replies = exchange(port, "S", 1.0, expect="STAT")
            return 0 if any(r.startswith("STAT") for r in replies) else (print(NO_REPLY_HELP) or 1)
        if cmd == "link-test":
            ok, times = 0, []
            for _ in range(50):
                start = time.monotonic()
                if any(r.startswith("PONG") for r in exchange(port, "P", 0.3, "PONG", echo=False)):
                    ok += 1
                    times.append((time.monotonic() - start) * 1000)
            avg = sum(times) / len(times) if times else 0
            print(f"replies {ok}/50, average round trip {avg:.1f} ms")
            if ok == 0:
                print(NO_REPLY_HELP)
            return 0 if ok >= 48 else 1
        if cmd == "monitor":
            print(f"listening {args.seconds:.0f}s (Ctrl+C to stop)...")
            exchange(port, "P", args.seconds)
            return 0
        if cmd == "send-target":
            x, y = int(args.args[0]), int(args.args[1])
            exchange(port, f"T {x} {y}", 0.3)
            return 0
        payload = "X " + " ".join([cmd] + args.args)
        replies = exchange(port, payload, 1.0, expect="OK") or []
        if not any(r.startswith(("OK", "ERR")) for r in replies):
            print(NO_REPLY_HELP)
            return 1
        if cmd in ("center", "pan", "tilt", "sweep"):
            print("Test mode: face tracking is paused until 'end' (or 60 s).")
        return 0 if any(r.startswith("OK") for r in replies) else 1


if __name__ == "__main__":
    sys.exit(main())
