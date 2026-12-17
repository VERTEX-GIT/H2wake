"""Face Landmarker model file: download once, verify, run offline."""

from __future__ import annotations

import hashlib
import urllib.request
from pathlib import Path

MODEL_URL = (
    "https://storage.googleapis.com/mediapipe-models/"
    "face_landmarker/face_landmarker/float16/1/face_landmarker.task"
)
# SHA-256 of the float16/1 model as downloaded on 2026-12-17 (3,758,596 bytes).
MODEL_SHA256 = "64184e229b263107bc2b804c6625db1341ff2bb731874b0bcc2fe6544e0bc9ff"
MIN_SIZE = 1_000_000


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for block in iter(lambda: handle.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def check(path: Path) -> tuple[bool, str]:
    """(usable, message).  A hash mismatch is reported but still usable."""
    if not path.exists():
        return False, f"{path.name} is missing"
    size = path.stat().st_size
    if size < MIN_SIZE:
        return False, f"{path.name} is only {size} bytes (incomplete download?)"
    if sha256(path) != MODEL_SHA256:
        return True, f"{path.name} differs from the pinned SHA-256 (different model version?)"
    return True, f"{path.name} OK ({size} bytes, SHA-256 verified)"


def download(path: Path, timeout: float = 30.0) -> None:
    temp_path = path.with_suffix(".download")
    with urllib.request.urlopen(MODEL_URL, timeout=timeout) as response:
        temp_path.write_bytes(response.read())
    if temp_path.stat().st_size < MIN_SIZE:
        temp_path.unlink()
        raise RuntimeError("downloaded model is too small; check the network")
    temp_path.replace(path)
