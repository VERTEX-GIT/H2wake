#!/usr/bin/env bash
# Back up and upload the Pico firmware over USB with mpremote (alternative to Thonny).
#
#   scripts/pico_upload.sh --backup-only     # copy files from the Pico to backup/
#   scripts/pico_upload.sh                   # backup, confirm, upload pico/main.py
#   scripts/pico_upload.sh --restore DIR     # put a backup back on the Pico
#
# The Pico must be connected by a USB *data* cable.  Close Thonny first.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
MPREMOTE=".setup/bin/mpremote"
[[ -x "$MPREMOTE" ]] || MPREMOTE="$(command -v mpremote || true)"
[[ -n "$MPREMOTE" ]] || { echo "mpremote missing: run scripts/install.sh" >&2; exit 1; }

MODE="upload"
RESTORE_DIR=""
case "${1:-}" in
  --backup-only) MODE="backup" ;;
  --restore) MODE="restore"; RESTORE_DIR="${2:?usage: --restore DIR}" ;;
  "") ;;
  *) echo "unknown option: $1" >&2; exit 2 ;;
esac

echo "==> Looking for the Pico"
"$MPREMOTE" connect auto exec "import sys; print('found', sys.implementation.name, sys.version)" \
  || { echo "Pico not found. Data cable? Thonny closed? (see docs/DEPLOYMENT_GUIDE.md)" >&2; exit 1; }

if [[ "$MODE" == "restore" ]]; then
  [[ -f "$RESTORE_DIR/main.py" ]] || { echo "$RESTORE_DIR/main.py not found" >&2; exit 1; }
  read -r -p "Overwrite the Pico's main.py with $RESTORE_DIR/main.py? [y/N] " a
  [[ "$a" =~ ^[Yy]$ ]] || { echo "cancelled"; exit 1; }
  "$MPREMOTE" connect auto cp "$RESTORE_DIR/main.py" :main.py
  if [[ -f "$RESTORE_DIR/calibration.json" ]]; then
    "$MPREMOTE" connect auto cp "$RESTORE_DIR/calibration.json" :calibration.json
  fi
  "$MPREMOTE" connect auto reset
  echo "[OK] restored from $RESTORE_DIR"
  exit 0
fi

BACKUP="backup/pico-$(date +%Y%m%d-%H%M%S)"
mkdir -p "$BACKUP"
echo "==> Backing up the Pico to $BACKUP"
"$MPREMOTE" connect auto ls : | tee "$BACKUP/file-list.txt"
for f in main.py calibration.json boot.py; do
  if grep -q " $f\$" "$BACKUP/file-list.txt"; then
    "$MPREMOTE" connect auto cp ":$f" "$BACKUP/$f"
    echo "    saved $f"
  fi
done
[[ "$MODE" == "backup" ]] && { echo "[OK] backup done"; exit 0; }

echo "==> Upload pico/main.py -> Pico main.py (calibration.json is kept)"
read -r -p "Overwrite the firmware on the Pico now? [y/N] " a
[[ "$a" =~ ^[Yy]$ ]] || { echo "cancelled (backup kept in $BACKUP)"; exit 1; }
"$MPREMOTE" connect auto cp pico/main.py :main.py
"$MPREMOTE" connect auto reset
echo "[OK] uploaded. The Pico restarts; servos attach at center after ~2 s."
