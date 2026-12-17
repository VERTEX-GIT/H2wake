#!/usr/bin/env bash
# Optional: start H2WAKE automatically when the Pi desktop logs in.
#
#   scripts/install_autostart.sh            # install (Python version)
#   scripts/install_autostart.sh --cpp      # install (C++ version, cpp/build/h2wake)
#   scripts/install_autostart.sh --remove   # remove
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ENTRY="$HOME/.config/autostart/h2wake.desktop"

if [[ "${1:-}" == "--remove" ]]; then
  rm -f "$ENTRY"
  echo "[OK] autostart removed ($ENTRY)"
  exit 0
fi

RUN_ARGS=""
if [[ "${1:-}" == "--cpp" ]]; then
  [[ -x "$ROOT/cpp/build/h2wake" ]] || { echo "cpp/build/h2wake missing: run scripts/install_cpp.sh" >&2; exit 1; }
  RUN_ARGS=" --cpp"
fi

echo "H2WAKE will start ~10 s after every desktop login (window + fan + servos)."
read -r -p "Install autostart? [y/N] " answer
[[ "$answer" =~ ^[Yy]$ ]] || { echo "cancelled"; exit 1; }

mkdir -p "$(dirname "$ENTRY")" "$ROOT/logs"
cat >"$ENTRY" <<DESKTOP
[Desktop Entry]
Type=Application
Name=H2WAKE
Comment=H2WAKE drowsiness monitor
Exec=/bin/bash -c 'sleep 10; exec "$ROOT/scripts/run.sh"$RUN_ARGS >>"$ROOT/logs/autostart.out" 2>&1'
Terminal=false
X-GNOME-Autostart-enabled=true
DESKTOP
echo "[OK] installed $ENTRY"
echo "     Logs: $ROOT/logs/h2wake.log, $ROOT/logs/autostart.out"
echo "     Remove with: scripts/install_autostart.sh --remove"
