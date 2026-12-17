"""Camera access for the Pi: USB webcam (OpenCV) or CSI camera (Picamera2).

Frames are captured in a background thread so a stalled or unplugged camera
never blocks the main loop; the thread reopens the camera with back-off.
"""

from __future__ import annotations

import logging
import sys
import threading
import time
from typing import Callable


class PiCamera:
    def __init__(self, picamera_class, width: int, height: int):
        self.camera = picamera_class()
        try:
            # Picamera2 RGB888 arrays are already in OpenCV's BGR order.
            config = self.camera.create_preview_configuration(
                main={"format": "RGB888", "size": (width, height)}
            )
            self.camera.configure(config)
            self.camera.start()
        except BaseException:
            self.camera.close()
            raise

    def read(self):
        return True, self.camera.capture_array()

    def release(self):
        self.camera.close()


def open_camera(selection: str, width: int, height: int):
    """selection: 'auto' (CSI if present, else USB 0), 'csi', or a USB index."""
    if selection in ("auto", "csi") and sys.platform == "linux":
        try:
            from picamera2 import Picamera2
        except ImportError:
            if selection == "csi":
                raise RuntimeError("CSI 카메라에는 python3-picamera2가 필요합니다.") from None
        else:
            if Picamera2.global_camera_info():
                return PiCamera(Picamera2, width, height)

    if selection == "csi":
        raise RuntimeError("CSI 카메라가 감지되지 않았습니다. 케이블 방향과 연결을 확인하세요.")

    import cv2

    index = 0 if selection == "auto" else int(selection)
    camera = cv2.VideoCapture(index)
    if not camera.isOpened():
        camera.release()
        raise RuntimeError(f"USB 카메라 {index}을(를) 열 수 없습니다. 연결/번호를 확인하세요.")
    camera.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    camera.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    camera.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    return camera


class CameraStream:
    FAILS_BEFORE_REOPEN = 5
    BACKOFF = (1.0, 2.0, 5.0)

    def __init__(self, selection: str, width: int, height: int,
                 opener: Callable = open_camera, logger: logging.Logger | None = None):
        self.selection = selection
        self.width = width
        self.height = height
        self.opener = opener
        self.log = logger or logging.getLogger("h2wake.camera")
        self.condition = threading.Condition()
        self.frame = None
        self.sequence = 0
        self.frame_time = 0.0
        self.error: str | None = None
        self.reopens = 0
        self.stopped = threading.Event()
        self.thread = threading.Thread(target=self._run, name="camera", daemon=True)

    def __enter__(self):
        self.thread.start()
        return self

    def __exit__(self, *exc):
        self.stop()

    def _set_error(self, message: str) -> None:
        if message != self.error:
            self.log.error("Camera: %s", message)
        self.error = message

    def _run(self) -> None:
        capture = None
        attempts = 0
        fails = 0
        while not self.stopped.is_set():
            if capture is None:
                try:
                    capture = self.opener(self.selection, self.width, self.height)
                except Exception as error:
                    self._set_error(f"open failed: {error}")
                    delay = self.BACKOFF[min(attempts, len(self.BACKOFF) - 1)]
                    attempts += 1
                    self.stopped.wait(delay)
                    continue
                if attempts or self.sequence:
                    self.reopens += 1
                self.log.info("Camera opened (%s)", self.selection)
                attempts = 0
                fails = 0
                self.error = None
            try:
                ok, frame = capture.read()
            except Exception as error:
                ok, frame = False, None
                self._set_error(f"read error: {error}")
            if not ok or frame is None:
                fails += 1
                if fails >= self.FAILS_BEFORE_REOPEN:
                    self._set_error(f"{fails} failed reads, reopening")
                    self._release(capture)
                    capture = None
                else:
                    self.stopped.wait(0.05)
                continue
            fails = 0
            with self.condition:
                self.frame = frame
                self.sequence += 1
                self.frame_time = time.monotonic()
                self.condition.notify_all()
        if capture is not None:
            self._release(capture)

    def _release(self, capture) -> None:
        try:
            capture.release()
        except Exception as error:
            self.log.warning("Camera release failed: %s", error)

    def read(self, after: int, timeout: float):
        """Wait for a frame newer than sequence `after`.

        Returns (frame, sequence) or (None, after) on timeout."""
        with self.condition:
            self.condition.wait_for(lambda: self.sequence > after or self.stopped.is_set(),
                                    timeout=timeout)
            if self.sequence > after:
                return self.frame, self.sequence
            return None, after

    @property
    def age(self) -> float:
        return time.monotonic() - self.frame_time if self.frame_time else float("inf")

    def stop(self) -> None:
        self.stopped.set()
        with self.condition:
            self.condition.notify_all()
        if self.thread.is_alive():
            self.thread.join(timeout=3)
