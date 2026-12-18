#!/usr/bin/env bash
# Build H2WAKE (C++) on the Pi 4B (Raspberry Pi OS 64-bit).
# Safe to run repeatedly.
#
#   scripts/install_cpp.sh              # Pi app (cpp/build/h2wake) + tests
#   scripts/install_cpp.sh --with-pico  # also the Pico firmware (h2wake_pico.uf2)
#   scripts/install_cpp.sh --with-pico --board pico2   # for a Pico 2 (RP2350)
#   scripts/install_cpp.sh --skip-apt
#
# --board pico (default; Pico / Pico H, RP2040 -- the current build) or pico2.
# Output: cpp/pico/build-<board>/h2wake_pico.uf2
#
# Does NOT flash the Pico, change boot/UART settings, or move servos/fan.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

ORT_VERSION=1.32.0
ORT_SHA256=81a46251dd90da4122f4b9ceb4433f836fbc79ee1eddffca7c09033af81a1939
PICO_SDK_TAG=2.3.1
WITH_PICO=0
SKIP_APT=0
FORCE=0
PICO_BOARD=pico
ARGS=("$@")
for ((i = 0; i < ${#ARGS[@]}; i++)); do
  arg="${ARGS[$i]}"
  case "$arg" in
    --board) i=$((i + 1)); PICO_BOARD="${ARGS[$i]:-}" ;;
    --board=*) PICO_BOARD="${arg#--board=}" ;;
    --with-pico) WITH_PICO=1 ;;
    --skip-apt) SKIP_APT=1 ;;
    --force) FORCE=1 ;;
    -h|--help) sed -n '2,15p' "$0"; exit 0 ;;
    *) echo "unknown option: $arg" >&2; exit 2 ;;
  esac
done

case "$PICO_BOARD" in
  pico|pico2) ;;
  *) echo "--board must be pico (RP2040) or pico2 (RP2350), got: $PICO_BOARD" >&2; exit 2 ;;
esac

step() { printf '\n==> %s\n' "$*"; }
ok() { printf '    [OK] %s\n' "$*"; }
fail() { printf '    [FAIL] %s\n' "$*" >&2; exit 1; }

ARCH="$(uname -m)"
if [[ "$ARCH" != "aarch64" && $FORCE -eq 0 ]]; then
  fail "64-bit Raspberry Pi OS (aarch64) required. Use --force to continue anyway."
fi

if [[ $SKIP_APT -eq 0 ]]; then
  step "System packages (apt)"
  PKGS=(build-essential cmake ninja-build pkg-config git curl libopencv-dev python3-serial)
  if [[ $WITH_PICO -eq 1 ]]; then
    PKGS+=(gcc-arm-none-eabi libnewlib-arm-none-eabi libstdc++-arm-none-eabi-newlib picotool)
  fi
  MISSING=()
  for pkg in "${PKGS[@]}"; do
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

step "ONNX Runtime ${ORT_VERSION} (aarch64)"
ORT_DIR="cpp/third_party/onnxruntime"
if [[ -f "$ORT_DIR/VERSION" && "$(cat "$ORT_DIR/VERSION")" == "$ORT_VERSION" ]]; then
  ok "already installed in $ORT_DIR"
else
  mkdir -p cpp/third_party
  TGZ="cpp/third_party/onnxruntime-linux-aarch64-${ORT_VERSION}.tgz"
  curl -fL -o "$TGZ.part" \
    "https://github.com/microsoft/onnxruntime/releases/download/v${ORT_VERSION}/onnxruntime-linux-aarch64-${ORT_VERSION}.tgz"
  echo "${ORT_SHA256}  $TGZ.part" | sha256sum -c - >/dev/null || fail "ONNX Runtime checksum mismatch"
  mv "$TGZ.part" "$TGZ"
  rm -rf "$ORT_DIR" "cpp/third_party/onnxruntime-linux-aarch64-${ORT_VERSION}"
  tar -xzf "$TGZ" -C cpp/third_party
  mv "cpp/third_party/onnxruntime-linux-aarch64-${ORT_VERSION}" "$ORT_DIR"
  echo "$ORT_VERSION" >"$ORT_DIR/VERSION"
  rm -f "$TGZ"
  ok "installed to $ORT_DIR"
fi

step "Build Pi app (cpp/build)"
cmake -S cpp -B cpp/build -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DONNXRUNTIME_ROOT="$ROOT/$ORT_DIR"
cmake --build cpp/build
ok "cpp/build/h2wake"

step "Self-test (no hardware)"
cpp/build/h2wake_tests >/tmp/h2wake_tests.log 2>&1 || { tail -30 /tmp/h2wake_tests.log; fail "tests failed (log: /tmp/h2wake_tests.log)"; }
tail -1 /tmp/h2wake_tests.log
cpp/build/h2wake_bench --frames 30 | tail -2

if [[ $WITH_PICO -eq 1 ]]; then
  step "Pico firmware (Pico SDK ${PICO_SDK_TAG})"
  SDK="cpp/third_party/pico-sdk"
  if [[ ! -d "$SDK/.git" ]]; then
    git clone --depth 1 -b "$PICO_SDK_TAG" https://github.com/raspberrypi/pico-sdk.git "$SDK"
    git -C "$SDK" submodule update --init --depth 1 lib/tinyusb
  fi
  PICO_BUILD="cpp/pico/build-$PICO_BOARD"
  PICO_SDK_PATH="$ROOT/$SDK" cmake -S cpp/pico -B "$PICO_BUILD" -G Ninja -DPICO_BOARD="$PICO_BOARD"
  cmake --build "$PICO_BUILD"
  ok "$PICO_BUILD/h2wake_pico.uf2 ($PICO_BOARD; flash: scripts/pico_flash_cpp.sh)"
fi

if [[ ! -f h2wake.conf ]]; then
  cp h2wake.conf.example h2wake.conf
  ok "created h2wake.conf"
fi

step "Done"
cat <<MSG
    Start:                   scripts/run.sh
    Benchmark inference:     cpp/build/h2wake_bench --threads 2
MSG
