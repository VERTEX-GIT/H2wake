#!/usr/bin/env python3
"""Pre-flight check for the Pi 4B (read-only; changes nothing).

  python3 tools/check_env.py            # system, UART, GPIO, camera, AI
  python3 tools/check_env.py --ai       # also run one real inference
"""

import argparse
import grp
import os
import platform
import subprocess
import sys
from pathlib import Path

import _path  # noqa: F401
from h2wake_config import ROOT, Settings, load_file

results = []


def report(level, name, message):
    results.append(level)
    print(f"[{level:4}] {name}: {message}")


def read(path):
    try:
        return Path(path).read_text(errors="replace")
    except OSError:
        return None


def check_system():
    model = (read("/proc/device-tree/model") or "").strip("\x00\n")
    report("OK" if "Raspberry Pi 4" in model else "WARN", "board", model or "unknown (not a Pi?)")
    arch = platform.machine()
    report("OK" if arch == "aarch64" else "WARN", "OS", f"{arch}, Python {platform.python_version()}"
           + ("" if arch == "aarch64" else " -- the guide assumes Raspberry Pi OS 64-bit"))
    groups = {grp.getgrgid(g).gr_name for g in os.getgroups()}
    for group in ("dialout", "gpio", "video"):
        report("OK" if group in groups else "WARN", f"group {group}",
               "member" if group in groups else "not a member (run scripts/install.sh, then log out/in)")


def check_uart(port):
    cmdline = read("/boot/firmware/cmdline.txt") or read("/boot/cmdline.txt") or ""
    config = read("/boot/firmware/config.txt") or read("/boot/config.txt") or ""
    if "console=serial0" in cmdline or "console=ttyS0" in cmdline or "console=ttyAMA0" in cmdline:
        report("FAIL", "serial console", "still enabled in cmdline.txt -> scripts/enable_uart.sh")
    else:
        report("OK", "serial console", "disabled")
    active = [line.strip() for line in config.splitlines() if line.strip().startswith("enable_uart")]
    report("OK" if "enable_uart=1" in active else "FAIL", "enable_uart",
           active[-1] if active else "not set -> scripts/enable_uart.sh")
    if os.path.exists(port):
        target = os.path.realpath(port)
        report("OK", "UART device", f"{port} -> {target}")
        if not os.access(port, os.R_OK | os.W_OK):
            report("FAIL", "UART access", f"no read/write permission on {target} (dialout group?)")
        result = subprocess.run(["fuser", target], capture_output=True, text=True)
        if result.stdout.strip():
            report("WARN", "UART in use", f"PIDs {result.stdout.strip()} have {target} open "
                   "(H2WAKE or a getty running?)")
    else:
        report("FAIL", "UART device", f"{port} missing -> scripts/enable_uart.sh and reboot")
    try:
        import serial  # noqa: F401
        report("OK", "pyserial", "installed")
    except ImportError:
        report("FAIL", "pyserial", "missing -> sudo apt install python3-serial")


def check_gpio(pin):
    chips = sorted(Path("/dev").glob("gpiochip*"))
    report("OK" if chips else "FAIL", "gpiochip", ", ".join(c.name for c in chips) or "none")
    try:
        import gpiozero  # noqa: F401
        import lgpio  # noqa: F401
        report("OK", "gpiozero/lgpio", "installed")
    except ImportError as error:
        report("FAIL", "gpiozero/lgpio", f"{error} -> sudo apt install python3-gpiozero python3-lgpio")
    if pin is not None and pin in (14, 15):
        report("FAIL", "fan gpio", f"GPIO{pin} is a UART pin")


def check_camera():
    nodes = sorted(Path("/dev").glob("video*"))
    report("OK" if nodes else "WARN", "USB/V4L2 nodes",
           ", ".join(n.name for n in nodes[:6]) or "none (no USB webcam?)")
    try:
        from picamera2 import Picamera2
        info = Picamera2.global_camera_info()
        report("OK" if info else "INFO", "CSI camera",
               ", ".join(i.get("Model", "?") for i in info) or "not detected")
    except ImportError:
        report("INFO", "CSI camera", "python3-picamera2 not installed")
    except Exception as error:
        report("WARN", "CSI camera", str(error))
    try:
        import cv2
        report("OK", "OpenCV", cv2.__version__)
    except ImportError:
        report("FAIL", "OpenCV", "missing -> sudo apt install python3-opencv")


def check_ai(settings, run_inference):
    import model_store

    usable, message = model_store.check(settings.model_file())
    report("OK" if usable and "verified" in message else "WARN" if usable else "FAIL", "model",
           message + ("" if usable else " -> scripts/download_model.sh"))
    python = ROOT / ".inference" / "bin" / "python"
    if not python.exists():
        report("FAIL", "inference env", ".inference missing -> scripts/install.sh")
        return
    result = subprocess.run([str(python), "-c", "import mediapipe, sys; print(mediapipe.__version__, "
                             "sys.version.split()[0])"], capture_output=True, text=True, timeout=120)
    if result.returncode != 0:
        report("FAIL", "mediapipe", result.stderr.strip().splitlines()[-1] if result.stderr else "import failed")
        return
    report("OK", "mediapipe", f"{result.stdout.strip()} in .inference")
    if run_inference and usable:
        import numpy as np
        from landmarks import LandmarkWorker

        try:
            with LandmarkWorker(settings.model_file(), 640, 480, start_timeout=120, timeout=10) as w:
                points = w.detect(np.zeros((480, 640, 3), dtype=np.uint8), 1)
            report("OK", "inference", f"worker answered ({len(points)} landmarks on a blank frame)")
        except Exception as error:
            report("FAIL", "inference", str(error))


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--ai", action="store_true", help="run one real inference")
    args = parser.parse_args()
    settings = Settings()
    for problem in load_file(ROOT / "h2wake.conf", settings):
        report("FAIL", "h2wake.conf", problem)
    port = settings.pico_port or "/dev/serial0"
    print(f"H2WAKE environment check (config: pico_port={port}, gpio={settings.gpio}, "
          f"camera={settings.camera})")
    check_system()
    check_uart(port)
    check_gpio(settings.gpio)
    check_camera()
    check_ai(settings, args.ai)
    fails = results.count("FAIL")
    warns = results.count("WARN")
    print(f"\nResult: {fails} FAIL, {warns} WARN")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
