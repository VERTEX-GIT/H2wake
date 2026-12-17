#!/usr/bin/env python3
"""Download and verify face_landmarker.task so H2WAKE can run offline.

Usage: python3 tools/download_model.py [--force]
"""

import argparse
import sys

import _path  # noqa: F401
import model_store
from h2wake_config import ROOT

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--force", action="store_true", help="download even if present")
    args = parser.parse_args()
    path = ROOT / "face_landmarker.task"
    usable, message = model_store.check(path)
    if usable and not args.force:
        print(f"[OK] {message}")
        return 0
    print(f"[..] {message}; downloading {model_store.MODEL_URL}")
    try:
        model_store.download(path)
    except Exception as error:
        print(f"[FAIL] download failed: {error}", file=sys.stderr)
        return 1
    usable, message = model_store.check(path)
    print(("[OK] " if usable else "[FAIL] ") + message)
    return 0 if usable else 1


if __name__ == "__main__":
    sys.exit(main())
