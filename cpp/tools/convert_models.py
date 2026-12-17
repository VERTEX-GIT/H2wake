#!/usr/bin/env python3
"""Rebuild cpp/models/*.onnx from MediaPipe's face_landmarker.task (run on a PC).

The C++ app runs the same two networks MediaPipe Face Landmarker uses
(face detector + 478-point landmark model) with ONNX Runtime.  The .onnx
files are committed, so this is only needed to regenerate them.

  python -m venv conv && conv/bin/pip install tensorflow tf2onnx onnx onnxruntime
  conv/bin/python cpp/tools/convert_models.py face_landmarker.task

Models: Google MediaPipe, Apache License 2.0.
"""

import subprocess
import sys
import tempfile
import zipfile
from pathlib import Path

OUT = Path(__file__).resolve().parent.parent / "models"
MODELS = ("face_detector", "face_landmarks_detector")


def main():
    task = Path(sys.argv[1] if len(sys.argv) > 1 else "face_landmarker.task")
    with tempfile.TemporaryDirectory() as tmp, zipfile.ZipFile(task) as bundle:
        for name in MODELS:
            bundle.extract(f"{name}.tflite", tmp)
            subprocess.run([sys.executable, "-m", "tf2onnx.convert", "--tflite",
                            f"{tmp}/{name}.tflite", "--output", str(OUT / f"{name}.onnx"),
                            "--opset", "17"], check=True)
    print("written:", ", ".join(str(OUT / f"{n}.onnx") for n in MODELS))


if __name__ == "__main__":
    main()
