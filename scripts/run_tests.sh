#!/usr/bin/env bash
# Run the hardware-free checks (works on a PC or on the Pi).
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
PYTHON="${PYTHON:-python3}"

echo "==> Python syntax"
"$PYTHON" -m py_compile main.py landmarks.py pico_tracking.py fan_signal.py camera.py \
  drowsiness.py h2wake_config.py model_store.py uart_protocol.py pico/main.py tools/*.py
echo "    OK"

if command -v mpy-cross >/dev/null; then
  echo "==> MicroPython compile (pico/main.py)"
  mpy-cross -o /dev/null pico/main.py && echo "    OK"
else
  echo "==> MicroPython compile skipped (pip install mpy-cross to enable)"
fi

if command -v micropython >/dev/null; then
  echo "==> Firmware logic on real MicroPython (unix port)"
  micropython tests/micropython_smoke.py
else
  echo "==> MicroPython smoke skipped (install micropython to enable)"
fi

echo "==> Unit tests"
"$PYTHON" -m unittest discover -s tests -t . -v
