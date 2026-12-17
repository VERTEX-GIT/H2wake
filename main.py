"""H2WAKE drowsiness monitor.

    +------------------------------------------------------------------+
    |  THIS FILE RUNS ON THE RASPBERRY PI 4B (system python3).         |
    |  It is NOT the Pico firmware -- that one is pico/main.py.        |
    |  Start it with scripts/run.sh (see docs/DEPLOYMENT_GUIDE.md).    |
    +------------------------------------------------------------------+

Camera -> Face Landmarker (separate Python 3.12 process) -> EAR drowsiness
  * drowsy  -> fan heartbeat on a GPIO (fan_signal.py) -> Pico drives fan
  * face    -> face offset over UART (pico_tracking.py) -> Pico pan/tilt
Any failure (camera, inference, link) puts the outputs in a safe state:
heartbeat stopped (fan off) and "no face" sent (servos hold, then center).
"""

import ctypes
import logging
import logging.handlers
import os
import signal
import sys
import time
from contextlib import ExitStack

import cv2
import numpy as np

from camera import CameraStream
from drowsiness import (AWAKE, DROWSY, EYES_CLOSED, LEFT_EYE, ONE_EYE_CLOSED, RIGHT_EYE,
                        DrowsinessDetector, calculate_ear)
from h2wake_config import load_settings
from landmarks import InferenceError, ResilientLandmarker
import model_store

WINDOW_NAME = "H2WAKE"
WINDOW_WIDTH = 640
WINDOW_HEIGHT = 480
STATS_INTERVAL = 30.0

EXIT_OK = 0
EXIT_ERROR = 1
EXIT_CONFIG = 2

STATUS_COLORS = {
    DROWSY: (0, 0, 255),
    EYES_CLOSED: (0, 200, 255),
    ONE_EYE_CLOSED: (255, 180, 0),
    AWAKE: (0, 255, 0),
}
WHITE = (255, 255, 255)
GREY = (160, 160, 160)


def setup_logging(settings):
    log_dir = settings.log_path()
    log = logging.getLogger("h2wake")
    log.setLevel(settings.log_level)
    log.propagate = False
    formatter = logging.Formatter("%(asctime)s %(levelname)-7s %(name)s: %(message)s")
    console = logging.StreamHandler(sys.stdout)
    console.setFormatter(formatter)
    log.addHandler(console)
    try:
        log_dir.mkdir(parents=True, exist_ok=True)
        handler = logging.handlers.RotatingFileHandler(
            log_dir / "h2wake.log", maxBytes=2_000_000, backupCount=5, encoding="utf-8")
        handler.setFormatter(formatter)
        log.addHandler(handler)
    except OSError as error:
        log.warning("File logging disabled (%s): %s", log_dir, error)
    return log


def ensure_model(settings, log):
    path = settings.model_file()
    usable, message = model_store.check(path)
    if usable:
        (log.info if "verified" in message else log.warning)("Model: %s", message)
        return path
    if not settings.allow_download:
        raise RuntimeError(f"Model: {message}. Run scripts/download_model.sh while online.")
    log.warning("Model: %s -> downloading (needs internet)...", message)
    try:
        model_store.download(path)
    except Exception as error:
        raise RuntimeError(
            f"Model download failed ({error}). Connect to the internet once and run "
            "scripts/download_model.sh") from error
    log.info("Model: %s", model_store.check(path)[1])
    return path


def create_window():
    cv2.namedWindow(WINDOW_NAME, cv2.WINDOW_AUTOSIZE)
    if sys.platform == "win32":
        user32 = ctypes.windll.user32
        user32.SetProcessDPIAware()
        x = (user32.GetSystemMetrics(0) - WINDOW_WIDTH) // 2
        y = (user32.GetSystemMetrics(1) - WINDOW_HEIGHT) // 2
        cv2.moveWindow(WINDOW_NAME, x, y)


def get_points(landmarks, indices, width, height):
    return np.array([(landmarks[i][0] * width, landmarks[i][1] * height) for i in indices])


class Monitor:
    def __init__(self, settings, log, camera, inference, pico_signal, tracker):
        self.settings = settings
        self.log = log
        self.camera = camera
        self.inference = inference
        self.pico_signal = pico_signal
        self.tracker = tracker
        self.detector = DrowsinessDetector(settings.ear_threshold, settings.drowsy_time)
        self.safe_reason = None
        self.warning_active = False
        self.stop_requested = False
        self.sequence = 0
        self.previous_time = time.monotonic()
        self.previous_timestamp = -1
        self.fps = 0.0
        self.next_stats = time.monotonic() + STATS_INTERVAL
        self.drowsy_events = 0

    # ---- outputs -----------------------------------------------------
    def set_safe(self, reason):
        """Fan heartbeat off, servos told 'no face'.  Idempotent."""
        if reason != self.safe_reason:
            if reason:
                self.log.warning("SAFE STATE: %s (fan heartbeat off, servos hold/center)", reason)
            elif self.safe_reason:
                self.log.info("Recovered from: %s", self.safe_reason)
            self.safe_reason = reason
        if reason:
            self.detector.reset()
            self.set_drowsy(False)
            if self.tracker is not None:
                self.tracker.send_no_face()

    def set_drowsy(self, drowsy):
        if self.pico_signal is not None:
            self.pico_signal.update(drowsy)
        if drowsy != self.warning_active:
            self.warning_active = drowsy
            if drowsy:
                self.drowsy_events += 1
            self.log.info("DROWSY %s", "ON" if drowsy else "OFF")

    # ---- main loop ---------------------------------------------------
    def run(self):
        if not self.settings.headless:
            create_window()
        while not self.stop_requested:
            frame, sequence = self.camera.read(self.sequence, timeout=0.25)
            now = time.monotonic()
            if frame is None:
                if self.camera.age > self.settings.camera_timeout:
                    self.set_safe(f"camera: {self.camera.error or 'no frames'}")
                    self.show_message(["NO CAMERA", self.camera.error or "waiting for frames"])
                elif self.tracker is not None:
                    self.tracker.poll()
                if self.handle_keys():
                    break
                self.periodic(now)
                continue
            self.sequence = sequence
            self.process(frame, now)
            if self.handle_keys():
                break
            self.periodic(now)

    def process(self, frame, now):
        frame = cv2.resize(cv2.flip(frame, 1), (WINDOW_WIDTH, WINDOW_HEIGHT))
        height, width = frame.shape[:2]
        rgb_frame = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        timestamp = max(int(now * 1000), self.previous_timestamp + 1)
        self.previous_timestamp = timestamp

        ai_error = None
        try:
            landmarks = self.inference.detect(rgb_frame, timestamp)
        except InferenceError as error:
            landmarks = None
            ai_error = str(error)

        delta = now - self.previous_time
        if delta > 0:
            self.fps = 0.9 * self.fps + 0.1 / delta
        self.previous_time = now

        left_ear = right_ear = float("nan")
        if ai_error:
            self.set_safe(f"inference: {ai_error}")
            assessment = None
            status, color = "AI ERROR", GREY
        else:
            self.set_safe(None)
            if landmarks:
                left_eye = get_points(landmarks, LEFT_EYE, width, height)
                right_eye = get_points(landmarks, RIGHT_EYE, width, height)
                left_ear = calculate_ear(left_eye)
                right_ear = calculate_ear(right_eye)
                assessment = self.detector.update(left_ear, right_ear, now)
            else:
                assessment = self.detector.no_face(now)
            status = assessment.status
            color = STATUS_COLORS.get(status, GREY)
            self.set_drowsy(assessment.drowsy)

            if landmarks:
                for eye, ear in ((left_eye, left_ear), (right_eye, right_ear)):
                    if not np.isfinite(ear):
                        eye_color = GREY
                    elif ear < self.settings.ear_threshold:
                        eye_color = (0, 0, 255)
                    else:
                        eye_color = (0, 255, 0)
                    cv2.polylines(frame, [eye.astype(np.int32)], True, eye_color, 2)

                face_points = np.array([(int(x * width), int(y * height)) for x, y in landmarks])
                x1, y1 = np.min(face_points, axis=0)
                x2, y2 = np.max(face_points, axis=0)
                x1, y1 = max(0, x1), max(0, y1)
                x2, y2 = min(width - 1, x2), min(height - 1, y2)
                if self.tracker is not None:
                    # The preview is mirrored; the camera's pan direction is not.
                    x_error = 1.0 - (x1 + x2) / width
                    y_error = (y1 + y2) / height - 1.0
                    self.tracker.send_target(x_error, y_error)
                cv2.rectangle(frame, (int(x1), int(y1)), (int(x2), int(y2)), color, 2)
            elif self.tracker is not None:
                self.tracker.send_no_face()

        if self.settings.headless:
            return
        closed = assessment.closed_duration if assessment else 0.0
        left_text = f"{left_ear:.3f}" if np.isfinite(left_ear) else "N/A"
        right_text = f"{right_ear:.3f}" if np.isfinite(right_ear) else "N/A"
        texts = [
            ("H2WAKE", WHITE),
            (f"STATUS: {status}", color),
            (f"LEFT EAR: {left_text}", WHITE),
            (f"RIGHT EAR: {right_text}", WHITE),
            (f"CLOSED: {closed:.1f}s", WHITE),
            (f"FPS: {self.fps:.1f}", WHITE),
        ]
        for i, (text, text_color) in enumerate(texts):
            cv2.putText(frame, text, (15, 30 + i * 27), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                        text_color, 2)
        self.draw_footer(frame)
        cv2.imshow(WINDOW_NAME, frame)

    def draw_footer(self, frame):
        parts = [f"AI {self.inference.status}"]
        if self.tracker is not None:
            parts.append(f"PICO {self.tracker.describe()}")
        if self.pico_signal is not None:
            parts.append("FAN HB ON" if self.pico_signal.beating else "FAN HB off")
        cv2.putText(frame, " | ".join(parts), (15, WINDOW_HEIGHT - 15),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, WHITE, 1)

    def show_message(self, lines):
        if self.settings.headless:
            return
        frame = np.zeros((WINDOW_HEIGHT, WINDOW_WIDTH, 3), dtype=np.uint8)
        for i, text in enumerate(lines):
            cv2.putText(frame, text[:60], (15, 40 + i * 30), cv2.FONT_HERSHEY_SIMPLEX,
                        0.6, (0, 0, 255) if i == 0 else WHITE, 2 if i == 0 else 1)
        self.draw_footer(frame)
        cv2.imshow(WINDOW_NAME, frame)

    def handle_keys(self):
        if self.settings.headless:
            return False
        key = cv2.waitKey(1) & 0xFF
        if key in (ord("q"), 27):  # Q or ESC
            self.log.info("Quit key pressed")
            return True
        try:
            if cv2.getWindowProperty(WINDOW_NAME, cv2.WND_PROP_VISIBLE) < 1:
                self.log.info("Window closed")
                return True
        except cv2.error:
            return True
        return False

    def periodic(self, now):
        if now < self.next_stats:
            return
        self.next_stats = now + STATS_INTERVAL
        parts = [f"fps={self.fps:.1f}",
                 f"infer_avg={self.inference.take_average_ms():.0f}ms",
                 f"ai={self.inference.status}",
                 f"ai_restarts={self.inference.restarts}",
                 f"camera_reopens={self.camera.reopens}",
                 f"drowsy_events={self.drowsy_events}"]
        if self.tracker is not None:
            s = self.tracker.stats
            parts.append(f"pico={self.tracker.describe()} sent={s['sent']} "
                         f"uart_errors={s['errors']} reconnects={s['reconnects']}")
        self.log.info("STATS %s", " ".join(parts))


def run(settings, log):
    from fan_signal import PicoSignal
    from pico_tracking import PicoTracker

    if (not settings.headless and sys.platform == "linux"
            and not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"))):
        raise RuntimeError("No desktop display found. Run on the Pi desktop, or add --headless.")

    model_path = ensure_model(settings, log)
    with ExitStack() as stack:
        pico_signal = None
        if settings.gpio is not None:
            pico_signal = stack.enter_context(PicoSignal(settings.gpio, logger=log.getChild("fan")))
        tracker = None
        if settings.pico_port:
            tracker = PicoTracker(settings.pico_port, logger=log.getChild("pico"))
            stack.callback(tracker.close)
            stack.callback(tracker.send_no_face, True)
        if pico_signal is None and tracker is None:
            log.info("Preview mode: no Pico output configured (set pico_port / gpio)")

        camera = stack.enter_context(CameraStream(
            settings.camera, WINDOW_WIDTH, WINDOW_HEIGHT, logger=log.getChild("camera")))
        inference = stack.enter_context(ResilientLandmarker(
            model_path, WINDOW_WIDTH, WINDOW_HEIGHT,
            start_timeout=settings.inference_start_timeout,
            timeout=settings.inference_timeout, logger=log.getChild("inference")))
        if pico_signal is not None:
            stack.callback(pico_signal.stop)
        if not settings.headless:
            stack.callback(cv2.destroyAllWindows)

        inference.ensure_running()  # load the model now, not on the first frame
        monitor = Monitor(settings, log, camera, inference, pico_signal, tracker)

        def request_stop(signum, _frame):
            log.info("Signal %d received, stopping", signum)
            monitor.stop_requested = True

        signal.signal(signal.SIGTERM, request_stop)
        monitor.run()


def main(argv=None):
    settings, problems, parser = load_settings(argv)
    if problems:
        for problem in problems:
            print(f"[H2WAKE] config error: {problem}", file=sys.stderr)
        return EXIT_CONFIG
    log = setup_logging(settings)
    log.info("H2WAKE start: camera=%s pico_port=%s gpio=%s ear_threshold=%.2f drowsy_time=%.1fs "
             "headless=%s", settings.camera, settings.pico_port or "-",
             settings.gpio if settings.gpio is not None else "-", settings.ear_threshold,
             settings.drowsy_time, settings.headless)
    try:
        run(settings, log)
    except KeyboardInterrupt:
        log.info("Interrupted (Ctrl+C)")
    except Exception as error:
        log.exception("Fatal: %s", error)
        return EXIT_ERROR
    finally:
        log.info("Program terminated.")
    return EXIT_OK


if __name__ == "__main__":
    sys.exit(main())
