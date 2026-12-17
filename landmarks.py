"""Run Face Landmarker with its own Python environment when available."""

import json
import struct
import subprocess
import sys
from pathlib import Path

TIMESTAMP = struct.Struct("<Q")


class LandmarkWorker:
    def __init__(self, model_path, width, height):
        script = Path(__file__).resolve()
        inference_python = script.parent / ".inference" / "bin" / "python"
        interpreter = inference_python if inference_python.exists() else sys.executable
        self.command = [
            str(interpreter), str(script), str(model_path), str(width), str(height)
        ]

    def __enter__(self):
        self.process = subprocess.Popen(
            self.command, stdin=subprocess.PIPE, stdout=subprocess.PIPE
        )
        if self.process.stdout.readline() != b"READY\n":
            self.close()
            raise RuntimeError("Face Landmarker could not start. Check the inference environment.")
        return self

    def __exit__(self, *exc):
        self.close()

    def close(self):
        try:
            try:
                self.process.stdin.close()
            except BrokenPipeError:
                pass
            try:
                self.process.wait(timeout=2)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()
        finally:
            self.process.stdout.close()

    def detect(self, rgb_frame, timestamp):
        try:
            self.process.stdin.write(TIMESTAMP.pack(timestamp))
            self.process.stdin.write(memoryview(rgb_frame).cast("B"))
            self.process.stdin.flush()
        except BrokenPipeError as error:
            raise RuntimeError("Face Landmarker stopped during inference.") from error
        response = self.process.stdout.readline()
        if not response:
            raise RuntimeError("Face Landmarker stopped during inference.")
        return json.loads(response)


def serve(model_path, width, height):
    import mediapipe as mp
    import numpy as np
    from mediapipe.tasks import python
    from mediapipe.tasks.python import vision

    options = vision.FaceLandmarkerOptions(
        base_options=python.BaseOptions(model_asset_path=model_path),
        running_mode=vision.RunningMode.VIDEO,
        num_faces=1,
        min_face_detection_confidence=0.6,
        min_face_presence_confidence=0.6,
        min_tracking_confidence=0.6,
    )
    incoming = sys.stdin.buffer
    outgoing = sys.stdout.buffer
    frame_size = width * height * 3
    with vision.FaceLandmarker.create_from_options(options) as detector:
        outgoing.write(b"READY\n")
        outgoing.flush()
        while header := incoming.read(TIMESTAMP.size):
            timestamp, = TIMESTAMP.unpack(header)
            data = incoming.read(frame_size)
            if len(data) != frame_size:
                break
            rgb_frame = np.frombuffer(data, dtype=np.uint8).reshape(height, width, 3)
            image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb_frame)
            result = detector.detect_for_video(image, timestamp)
            points = [(point.x, point.y) for point in result.face_landmarks[0]] if result.face_landmarks else []
            outgoing.write(json.dumps(points, separators=(",", ":")).encode("ascii") + b"\n")
            outgoing.flush()


if __name__ == "__main__":
    _, model, width, height = sys.argv
    serve(model, int(width), int(height))

