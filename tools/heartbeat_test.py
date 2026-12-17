#!/usr/bin/env python3
"""Send the drowsy fan heartbeat from the Pi for a few seconds (run on the Pi).

Tests the whole fan path: Pi GPIO17 -> Pico GP16 -> Pico GP17 -> fan driver.
The fan should start within ~0.5 s and stop about 1.2 s after this ends.
Stop H2WAKE first (it uses the same GPIO).

  python3 tools/heartbeat_test.py --seconds 3 [--gpio 17] [--yes]
"""

import argparse
import sys
import time

import _path  # noqa: F401


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--gpio", type=int, default=17)
    parser.add_argument("--seconds", type=float, default=3.0)
    parser.add_argument("--yes", action="store_true")
    args = parser.parse_args()
    seconds = max(0.5, min(args.seconds, 10.0))
    if not args.yes:
        answer = input(f"Fan will run ~{seconds:.0f}s via GPIO{args.gpio}. Continue? [y/N] ")
        if answer.strip().lower() not in ("y", "yes"):
            print("cancelled")
            return 1
    from fan_signal import PicoSignal

    with PicoSignal(args.gpio) as signal:
        print(f"heartbeat ON for {seconds:.1f}s")
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            signal.update(True)
            time.sleep(0.05)
        signal.stop()
        print("heartbeat OFF -> fan must stop within ~1.5 s")
        time.sleep(1.5)
    return 0


if __name__ == "__main__":
    sys.exit(main())
