#!/usr/bin/env bash
# H2WAKE installer for Raspberry Pi OS 64-bit (Pi 4B).  Safe to run repeatedly.
#
#   scripts/install.sh            # full install
#   scripts/install.sh --skip-apt # skip system packages
#
# Does NOT: flash the Pico, change UART/boot settings (see enable_uart.sh),
# move servos or run the fan.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

SKIP_APT=0
FORCE=0
for arg in "$@"; do
  case "$arg" in
    --skip-apt) SKIP_APT=1 ;;
    --force) FORCE=1 ;;
    -h|--help) sed -n '2,10p' "$0"; exit 0 ;;
    *) echo "unknown option: $arg" >&2; exit 2 ;;
  esac
done

step() { printf '\n==> %s\n' "$*"; }
ok() { printf '    [OK] %s\n' "$*"; }
warn() { printf '    [WARN] %s\n' "$*"; }
fail() { printf '    [FAIL] %s\n' "$*" >&2; exit 1; }

step "System check"
ARCH="$(uname -m)"
MODEL="$(tr -d '\0' </proc/device-tree/model 2>/dev/null || echo unknown)"
echo "    board: $MODEL / arch: $ARCH"
if [[ "$ARCH" != "aarch64" && $FORCE -eq 0 ]]; then
  fail "64-bit Raspberry Pi OS (aarch64) required. Use --force to continue anyway."
fi

APT_PACKAGES=(
  python3-venv python3-pip python3-opencv python3-numpy python3-gpiozero python3-lgpio
  python3-picamera2 python3-serial psmisc v4l-utils
)
if [[ $SKIP_APT -eq 0 ]]; then
  step "System packages (apt)"
  MISSING=()
  for pkg in "${APT_PACKAGES[@]}"; do
    STATUS="$(dpkg-query -W -f='${Status}' "$pkg" 2>/dev/null || true)"
    [[ "$STATUS" == "install ok installed" ]] || MISSING+=("$pkg")
  done
  if [[ ${#MISSING[@]} -gt 0 ]]; then
    echo "    installing: ${MISSING[*]}"
    sudo apt-get update
    sudo apt-get install -y "${MISSING[@]}"
  fi
  ok "apt packages present"
fi

step "Tool environment (.setup: uv, mpremote)"
if [[ ! -x .setup/bin/python ]]; then
  /usr/bin/python3 -m venv .setup
fi
.setup/bin/python -m pip install --quiet --upgrade pip uv mpremote
ok ".setup ready"

step "Inference environment (.inference: Python 3.12 + MediaPipe)"
if [[ ! -x .inference/bin/python ]]; then
  .setup/bin/uv venv --python 3.12 .inference
fi
.setup/bin/uv pip install --python .inference/bin/python --only-binary=:all: -r requirements.txt
if .inference/bin/python -c "import mediapipe" 2>/dev/null; then
  ok "mediapipe $(.inference/bin/python -c 'import mediapipe; print(mediapipe.__version__)')"
else
  fail "mediapipe import failed in .inference"
fi

step "Face Landmarker model (offline use)"
/usr/bin/python3 tools/download_model.py || warn "model download failed; rerun scripts/download_model.sh when online"

step "Settings file"
if [[ -f h2wake.conf ]]; then
  ok "h2wake.conf exists (kept as is)"
else
  cp h2wake.conf.example h2wake.conf
  ok "created h2wake.conf from h2wake.conf.example"
fi
mkdir -p logs

step "User groups (serial, GPIO, camera)"
NEED=()
for group in dialout gpio video; do
  if getent group "$group" >/dev/null && [[ " $(id -nG "$USER") " != *" $group "* ]]; then
    NEED+=("$group")
  fi
done
if [[ ${#NEED[@]} -gt 0 ]]; then
  sudo usermod -aG "$(IFS=,; echo "${NEED[*]}")" "$USER"
  warn "added $USER to ${NEED[*]} -- log out and back in (or reboot) to apply"
else
  ok "$USER is in dialout, gpio, video"
fi

step "Done"
cat <<MSG
    Next:
      1. UART setup (once):        scripts/enable_uart.sh   (then reboot)
      2. Check everything:         python3 tools/check_env.py --ai
      3. Check cameras:            python3 tools/camera_check.py
      4. Start H2WAKE:             scripts/run.sh
MSG
