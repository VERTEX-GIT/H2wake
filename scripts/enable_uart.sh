#!/usr/bin/env bash
# Enable the GPIO UART for the Pico and disable the Linux serial console.
# Changes /boot/firmware config via raspi-config; needs a reboot.  Idempotent.
set -euo pipefail

command -v raspi-config >/dev/null || { echo "raspi-config not found (not Raspberry Pi OS?)" >&2; exit 1; }

CONS="$(sudo raspi-config nonint get_serial_cons 2>/dev/null || echo '?')"
HW="$(sudo raspi-config nonint get_serial_hw 2>/dev/null || echo '?')"
# raspi-config: 0 = enabled, 1 = disabled
if [[ "$CONS" == "1" && "$HW" == "0" ]]; then
  echo "[OK] UART already enabled and serial console already disabled. Nothing to do."
  exit 0
fi

echo "This will: disable the login shell on serial, enable the serial hardware (UART)."
read -r -p "Apply now? [y/N] " answer
[[ "$answer" =~ ^[Yy]$ ]] || { echo "cancelled"; exit 1; }

sudo raspi-config nonint do_serial_cons 1
sudo raspi-config nonint do_serial_hw 0
echo "[OK] Done. Reboot to apply:  sudo reboot"
