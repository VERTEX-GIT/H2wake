"""Run Face Landmarker in its own Python environment, with timeouts.

Runs on the Pi.  The camera/GPIO app uses the system Python; MediaPipe runs
in .inference/ (Python 3.12) as a child process connected by pipes.

* Startup and every frame have a deadline: a hung worker is killed instead
  of freezing the app (InferenceTimeout).
* ResilientLandmarker restarts a dead or hung worker with back-off, so the
  caller only has to switch the outputs to a safe state while it is down.
"""

from __future__ import annotations

import json
import logging
import queue
import struct
import subprocess
import sys
import threading
import time
from pathlib import Path

TIMESTAMP = struct.Struct("<Q")
READY = b"READY\n"


class InferenceError(RuntimeError):
    """Inference failed for this frame (worker may still be alive)."""


class InferenceTimeout(InferenceError):
    """The worker did not answer in time and has been killed."""


class InferenceUnavailable(InferenceError):
    """No worker is running right now (waiting to restart)."""


def default_command(model_path, width, height) -> list[str]:
    script = Path(__file__).resolve()
    inference_python = script.parent / ".inference" / "bin" / "python"
    interpreter = inference_python if inference_python.exists() else Path(sys.executable)
    return [str(interpreter), str(script), str(model_path), str(width), str(height)]


class LandmarkWorker:
    def __init__(self, model_path, width, height, start_timeout: float = 60.0,
                 timeout: float = 3.0, command: list[str] | None = None):
        self.command = command or default_command(model_path, width, height)
        self.frame_size = width * height * 3
        self.start_timeout = start_timeout
        self.timeout = timeout
        self.process: subprocess.Popen | None = None
        self.requests: queue.Queue = queue.Queue(maxsize=1)
        self.responses: queue.Queue = queue.Queue()

    # ---- lifecycle ---------------------------------------------------
    def __enter__(self):
        self.start()
        return self

    def __exit__(self, *exc):
        self.close()

    def start(self) -> None:
        self.process = subprocess.Popen(
            self.command, stdin=subprocess.PIPE, stdout=subprocess.PIPE
        )
        threading.Thread(target=self._read_loop, args=(self.process,), daemon=True,
                         name="landmarks-reader").start()
        threading.Thread(target=self._write_loop, args=(self.process,), daemon=True,
                         name="landmarks-writer").start()
        try:
            first = self.responses.get(timeout=self.start_timeout)
        except queue.Empty:
            self.close()
            raise InferenceTimeout(
                f"Face Landmarker did not start within {self.start_timeout:.0f}s"
            ) from None
        if first != READY:
            code = self.process.poll()
            self.close()
            raise InferenceError(
                "Face Landmarker could not start (exit code "
                f"{code}). Check .inference and face_landmarker.task."
            )

    @property
    def alive(self) -> bool:
        return self.process is not None and self.process.poll() is None

    def close(self) -> None:
        process, self.process = self.process, None
        if process is None:
            return
        try:
            self.requests.put_nowait(None)
        except queue.Full:
            pass
        try:
            if process.stdin:
                process.stdin.close()
        except (BrokenPipeError, OSError):
            pass
        try:
            process.wait(timeout=2)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()
        finally:
            if process.stdout:
                process.stdout.close()

    def kill(self) -> None:
        if self.process is not None and self.process.poll() is None:
            self.process.kill()
        self.close()

    # ---- I/O threads -------------------------------------------------
    def _read_loop(self, process) -> None:
        try:
            for line in iter(process.stdout.readline, b""):
                self.responses.put(line)
        except (OSError, ValueError):
            pass
        self.responses.put(b"")  # EOF marker

    def _write_loop(self, process) -> None:
        while True:
            item = self.requests.get()
            if item is None or process.poll() is not None:
                return
            timestamp, data = item
            try:
                process.stdin.write(TIMESTAMP.pack(timestamp))
                process.stdin.write(data)
                process.stdin.flush()
            except (BrokenPipeError, OSError, ValueError):
                return

    # ---- inference ---------------------------------------------------
    def detect(self, rgb_frame, timestamp: int):
        """Return a list of (x, y) normalised points; [] when no face."""
        if not self.alive:
            raise InferenceError("Face Landmarker is not running.")
        data = memoryview(rgb_frame).cast("B")
        if len(data) != self.frame_size:
            raise InferenceError(f"frame is {len(data)} bytes, expected {self.frame_size}")
        while not self.responses.empty():  # never pair a stale answer
            self.responses.get_nowait()
        try:
            self.requests.put((timestamp, bytes(data)), timeout=self.timeout)
            response = self.responses.get(timeout=self.timeout)
        except (queue.Empty, queue.Full):
            self.kill()
            raise InferenceTimeout(
                f"Face Landmarker gave no answer within {self.timeout:.1f}s; worker killed"
            ) from None
        if not response:
            code = self.process.poll() if self.process else None
            self.close()
            raise InferenceError(f"Face Landmarker stopped (exit code {code}).")
        try:
            result = json.loads(response)
        except ValueError:
            raise InferenceError(f"bad worker output: {response[:60]!r}") from None
        if isinstance(result, dict):
            raise InferenceError(f"worker error: {result.get('error')}")
        return result


class ResilientLandmarker:
    """LandmarkWorker that restarts itself with back-off after failures."""

    BACKOFF = (1.0, 2.0, 5.0, 10.0)

    def __init__(self, model_path, width, height, start_timeout=60.0, timeout=3.0,
                 command=None, logger: logging.Logger | None = None, clock=time.monotonic):
        self.args = (model_path, width, height)
        self.kwargs = dict(start_timeout=start_timeout, timeout=timeout, command=command)
        self.log = logger or logging.getLogger("h2wake.inference")
        self.clock = clock
        self.worker: LandmarkWorker | None = None
        self.failures = 0
        self.restarts = 0
        self.next_start = 0.0
        self.last_error: str | None = None
        self.total_ms = 0.0
        self.frames = 0

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def _fail(self, error: Exception) -> None:
        if self.worker is not None:
            self.worker.kill()
            self.worker = None
        delay = self.BACKOFF[min(self.failures, len(self.BACKOFF) - 1)]
        self.failures += 1
        self.next_start = self.clock() + delay
        self.last_error = str(error)
        self.log.error("Inference failure: %s (restart in %.0fs)", error, delay)

    def ensure_running(self) -> bool:
        if self.worker is not None:
            return True
        if self.clock() < self.next_start:
            return False
        self.log.info("Starting Face Landmarker worker...")
        worker = LandmarkWorker(*self.args, **self.kwargs)
        started = time.monotonic()
        try:
            worker.start()
        except Exception as error:
            self._fail(error)
            return False
        if self.failures:
            self.restarts += 1
        self.worker = worker
        self.log.info("Face Landmarker ready in %.1fs", time.monotonic() - started)
        return True

    def detect(self, rgb_frame, timestamp: int):
        if not self.ensure_running():
            raise InferenceUnavailable(self.last_error or "inference worker restarting")
        started = time.monotonic()
        try:
            result = self.worker.detect(rgb_frame, timestamp)
        except InferenceTimeout as error:
            self._fail(error)
            raise
        except InferenceError as error:
            if self.worker is None or not self.worker.alive:
                self._fail(error)
            raise
        self.failures = 0
        self.frames += 1
        self.total_ms += (time.monotonic() - started) * 1000
        return result

    def take_average_ms(self) -> float:
        average = self.total_ms / self.frames if self.frames else 0.0
        self.total_ms = 0.0
        self.frames = 0
        return average

    @property
    def status(self) -> str:
        return "OK" if self.worker is not None else "RESTARTING"

    def close(self) -> None:
        if self.worker is not None:
            self.worker.close()
            self.worker = None


def serve(model_path, width, height):
    """Worker process entry point (runs inside .inference)."""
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
    last_timestamp = -1
    with vision.FaceLandmarker.create_from_options(options) as detector:
        outgoing.write(READY)
        outgoing.flush()
        while True:
            header = incoming.read(TIMESTAMP.size)
            if len(header) != TIMESTAMP.size:
                break
            timestamp, = TIMESTAMP.unpack(header)
            data = incoming.read(frame_size)
            if len(data) != frame_size:
                break
            try:
                timestamp = max(timestamp, last_timestamp + 1)
                last_timestamp = timestamp
                rgb_frame = np.frombuffer(data, dtype=np.uint8).reshape(height, width, 3)
                image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb_frame)
                result = detector.detect_for_video(image, timestamp)
                points = ([(point.x, point.y) for point in result.face_landmarks[0]]
                          if result.face_landmarks else [])
                reply = json.dumps(points, separators=(",", ":"))
            except Exception as error:  # report, keep serving
                reply = json.dumps({"error": f"{type(error).__name__}: {error}"})
            outgoing.write(reply.encode("ascii") + b"\n")
            outgoing.flush()


if __name__ == "__main__":
    _, model, width, height = sys.argv
    serve(model, int(width), int(height))
