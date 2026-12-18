#!/usr/bin/env bash
# Back up and flash the C++ Pico firmware (h2wake_pico.uf2) with picotool.
#
#   scripts/pico_flash_cpp.sh --backup-only     # save the Pico's flash to backup/
#   scripts/pico_flash_cpp.sh [file.uf2]        # backup, confirm, flash, reboot
#
# The Pico must be connected by USB.  If it is running H2WAKE firmware
# (C++ or MicroPython) picotool can usually reboot it into BOOTSEL by itself;
# otherwise hold BOOTSEL while plugging it in.  Manual alternative: copy the
# .uf2 onto the RPI-RP2 drive (docs/DEPLOYMENT_GUIDE_CPP.md).
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
command -v picotool >/dev/null || { echo "picotool missing: sudo apt install picotool" >&2; exit 1; }

UF2="cpp/pico/build-pico2/h2wake_pico.uf2"
MODE="flash"
case "${1:-}" in
  --backup-only) MODE="backup" ;;
  "") ;;
  *) UF2="$1" ;;
esac

if [[ "$MODE" == flash ]]; then
  # Reject stale RP2040 artifacts before touching a connected board.
  python3 - "$UF2" <<'CHECK_UF2'
import struct, sys
from pathlib import Path
data = Path(sys.argv[1]).read_bytes()
if not data or len(data) % 512:
    sys.exit("Invalid UF2 length")
ids = set()
for offset in range(0, len(data), 512):
    a,b,flags,addr,size,index,count,family = struct.unpack_from("<8I", data, offset)
    if (a,b) != (0x0A324655,0x9E5D5157) or struct.unpack_from("<I", data, offset+508)[0] != 0x0AB16F30:
        sys.exit("Invalid UF2 block")
    if flags & 0x2000:
        ids.add(family)
if 0xe48bff59 not in ids or 0xe48bff56 in ids:
    sys.exit("Expected Pico 2 Arm Secure UF2. Rebuild with scripts/install_cpp.sh --with-pico")
CHECK_UF2
fi

echo "==> Looking for the Pico (rebooting it into BOOTSEL if needed)"
if ! picotool info -f >/dev/null 2>&1 && ! picotool info >/dev/null 2>&1; then
  echo "Pico not found. Hold BOOTSEL while plugging the USB cable in, then retry." >&2
  exit 1
fi

BACKUP="backup/pico-$(date +%Y%m%d-%H%M%S)"
mkdir -p "$BACKUP"
echo "==> Backing up the whole flash to $BACKUP/pico-flash.uf2 (restore: picotool load -x that file)"
picotool save -a "$BACKUP/pico-flash.uf2" -f
[[ "$MODE" == "backup" ]] && { echo "[OK] backup done"; picotool reboot >/dev/null 2>&1 || true; exit 0; }

[[ -f "$UF2" ]] || { echo "$UF2 not found: scripts/install_cpp.sh --with-pico" >&2; exit 1; }
echo "==> Flash $UF2 (servo calibration in the last flash sector is kept)"
read -r -p "Overwrite the Pico firmware now? [y/N] " a
[[ "$a" =~ ^[Yy]$ ]] || { echo "cancelled (backup kept in $BACKUP)"; picotool reboot >/dev/null 2>&1 || true; exit 1; }
picotool load -x "$UF2" -f
echo "[OK] flashed. The Pico restarts; servos attach at center after ~2 s."
