#!/usr/bin/env bash
# Build the C++ version of H2WAKE on the Pi 4B (Raspberry Pi OS 64-bit).
# Safe to run repeatedly.
#
#   scripts/install_cpp.sh              # Pi app (cpp/build/h2wake) + tests
#   scripts/install_cpp.sh --with-pico  # also the Pico firmware (h2wake_pico.uf2)
#   scripts/install_cpp.sh --skip-apt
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
for arg in "$@"; do
  case "$arg" in
    --with-pico) WITH_PICO=1 ;;
    --skip-apt) SKIP_APT=1 ;;
    --force) FORCE=1 ;;
    -h|--help) sed -n '2,11p' "$0"; exit 0 ;;
    *) echo "unknown option: $arg" >&2; exit 2 ;;
  esac
done

step() { printf '\n==> %s\n' "$*"; }
ok() { printf '    [OK] %s\n' "$*"; }
fail() { printf '    [FAIL] %s\n' "$*" >&2; exit 1; }

ARCH="$(uname -m)"
if [[ "$ARCH" != "aarch64" && $FORCE -eq 0 ]]; then
  fail "64-bit Raspberry Pi OS (aarch64) required. Use --force to continue anyway."
fi

if [[ $SKIP_APT -eq 0 ]]; then
  step "System packages (apt)"
  PKGS=(build-essential cmake ninja-build pkg-config git curl libopencv-dev liblgpio-dev python3-serial)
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
cmake -S cpp -B cpp/build -G Ninja -DCMAKE_BUILD_TYPE=Release -DH2WAKE_WITH_LGPIO=ON \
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
  PICO_SDK_PATH="$ROOT/$SDK" cmake -S cpp/pico -B cpp/pico/build -G Ninja -DPICO_BOARD=pico
  cmake --build cpp/pico/build
  ok "cpp/pico/build/h2wake_pico.uf2 (flash: scripts/pico_flash_cpp.sh)"
fi

if [[ ! -f h2wake.conf ]]; then
  cp h2wake.conf.example h2wake.conf
  ok "created h2wake.conf"
fi

step "Done"
cat <<MSG
    Start the C++ version:   scripts/run.sh --cpp
    Benchmark inference:     cpp/build/h2wake_bench --threads 2
MSG
