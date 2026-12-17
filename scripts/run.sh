#!/usr/bin/env bash
# Start H2WAKE (C++ app, cpp/build/h2wake) on the Pi 4B and restart it
# automatically after a crash.  Build it first: scripts/install_cpp.sh
#
#   scripts/run.sh                 # uses h2wake.conf
#   scripts/run.sh --camera 1      # extra options are passed to cpp/build/h2wake
#
# Exit with Q/Esc in the window (or Ctrl+C here): no restart.
set -uo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT" || exit 1
mkdir -p logs

[[ "${1:-}" == "--cpp" ]] && shift   # accepted for older instructions
[[ -x cpp/build/h2wake ]] || { echo "[run.sh] cpp/build/h2wake missing: run scripts/install_cpp.sh" >&2; exit 2; }
CMD=(cpp/build/h2wake)

CHILD=0
STOP=0
on_signal() {
  STOP=1
  [[ $CHILD -ne 0 ]] && kill -TERM "$CHILD" 2>/dev/null
}
trap on_signal INT TERM

RESTARTS=()
while :; do
  echo "[run.sh] $(date '+%F %T') starting H2WAKE" | tee -a logs/run.log
  "${CMD[@]}" "$@" &
  CHILD=$!
  wait "$CHILD"
  CODE=$?
  # wait returns early when a trapped signal arrives; collect the real status
  if kill -0 "$CHILD" 2>/dev/null; then wait "$CHILD"; CODE=$?; fi
  CHILD=0
  echo "[run.sh] $(date '+%F %T') H2WAKE exited with code $CODE" | tee -a logs/run.log
  if [[ $STOP -eq 1 || $CODE -eq 0 ]]; then
    exit 0
  fi
  if [[ $CODE -eq 2 ]]; then
    echo "[run.sh] configuration error: fix h2wake.conf / options (see message above)" >&2
    exit 2
  fi
  NOW=$(date +%s)
  RECENT=()
  for t in ${RESTARTS[@]+"${RESTARTS[@]}"}; do
    (( NOW - t < 120 )) && RECENT+=("$t")
  done
  RESTARTS=(${RECENT[@]+"${RECENT[@]}"} "$NOW")
  DELAY=3
  if [[ ${#RESTARTS[@]} -gt 5 ]]; then
    DELAY=30
    echo "[run.sh] crashing repeatedly; check logs/h2wake.log. Waiting ${DELAY}s." >&2
  fi
  sleep "$DELAY" &
  wait $! || true
  [[ $STOP -eq 1 ]] && exit 0
done
