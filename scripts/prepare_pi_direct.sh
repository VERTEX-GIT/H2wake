#!/usr/bin/env bash
# Export the Pi 4B's two PWM channels and grant their controls to the app user.
set -euo pipefail
if (( EUID != 0 )) || [[ -z ${SUDO_USER:-} || $SUDO_USER == root ]]; then
  echo 'Run with sudo from the account that runs H2WAKE.' >&2
  exit 2
fi

chip=
for candidate in /sys/class/pwm/pwmchip*; do
  device=$(readlink -f "$candidate/device" 2>/dev/null || true)
  if [[ ${device##*/} == fe20c000.pwm ]]; then
    chip=$candidate
    break
  fi
done
if [[ -z $chip ]]; then
  echo 'Pi 4B hardware PWM unavailable. See docs/PI4_DIRECT.md.' >&2
  exit 2
fi

for channel in 0 1; do
  if [[ ! -d $chip/pwm$channel ]]; then
    printf '%s\n' "$channel" > "$chip/export"
  fi
  path=$chip/pwm$channel
  for ((attempt=0; attempt<20; attempt++)); do
    [[ -e $path/enable && -e $path/period && -e $path/duty_cycle ]] && break
    sleep 0.05
  done
  chown "$SUDO_USER" "$path/enable" "$path/period" "$path/duty_cycle"
done
printf 'PWM ready at %s for %s\n' "$chip" "$SUDO_USER"
