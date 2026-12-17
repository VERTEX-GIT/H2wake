#!/usr/bin/env bash
# Download/verify face_landmarker.task so H2WAKE runs without internet.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
exec /usr/bin/env python3 tools/download_model.py "$@"
