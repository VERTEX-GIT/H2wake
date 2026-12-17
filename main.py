import argparse
import sys
from contextlib import ExitStack

import cv2
import numpy as np
import time
import urllib.request
import ctypes

from pathlib import Path
from landmarks import LandmarkWorker
from pico_tracking import PicoTracker


# 기본 설정
EAR_THRESHOLD = 0.20
DROWSY_TIME = 1.5

WINDOW_NAME = "H2WAKE"
WINDOW_WIDTH = 640
WINDOW_HEIGHT = 480

LEFT_EYE = [362, 385, 387, 263, 373, 380]
RIGHT_EYE = [33, 160, 158, 133, 153, 144]

MODEL_PATH = Path(__file__).resolve().parent / "face_landmarker.task"

MODEL_URL = (
    "https://storage.googleapis.com/mediapipe-models/"
    "face_landmarker/face_landmarker/float16/1/"
    "face_landmarker.task"
)


def download_model():
    if not MODEL_PATH.exists():
        print("[H2WAKE] Downloading AI model...")

        temp_path = MODEL_PATH.with_suffix(".download")
        with urllib.request.urlopen(MODEL_URL, timeout=30) as response:
            temp_path.write_bytes(response.read())
        temp_path.replace(MODEL_PATH)

        print("[H2WAKE] Download complete.")


def create_window():
    cv2.namedWindow(WINDOW_NAME, cv2.WINDOW_AUTOSIZE)
    if sys.platform == "win32":
        user32 = ctypes.windll.user32
        user32.SetProcessDPIAware()
        x = (user32.GetSystemMetrics(0) - WINDOW_WIDTH) // 2
        y = (user32.GetSystemMetrics(1) - WINDOW_HEIGHT) // 2
        cv2.moveWindow(WINDOW_NAME, x, y)


class PiCamera:
    def __init__(self, picamera_class):
        self.camera = picamera_class()
        try:
            # Picamera2의 RGB888은 배열에서 OpenCV가 사용하는 BGR 순서다.
            config = self.camera.create_preview_configuration(
                main={"format": "RGB888", "size": (WINDOW_WIDTH, WINDOW_HEIGHT)}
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


def open_camera(selection):
    if selection in ("auto", "csi") and sys.platform == "linux":
        try:
            from picamera2 import Picamera2
        except ImportError:
            if selection == "csi":
                raise RuntimeError("CSI 카메라에는 python3-picamera2가 필요합니다.") from None
        else:
            if Picamera2.global_camera_info():
                return PiCamera(Picamera2)

    if selection == "csi":
        raise RuntimeError("CSI 카메라가 감지되지 않았습니다.")

    index = 0 if selection == "auto" else int(selection)
    camera = cv2.VideoCapture(index)
    if not camera.isOpened():
        camera.release()
        raise RuntimeError(f"카메라 {index}을(를) 열 수 없습니다. 카메라 연결을 확인하세요.")
    camera.set(cv2.CAP_PROP_FRAME_WIDTH, WINDOW_WIDTH)
    camera.set(cv2.CAP_PROP_FRAME_HEIGHT, WINDOW_HEIGHT)
    return camera


def distance(p1, p2):
    return np.linalg.norm(p1 - p2)


def calculate_ear(eye):
    vertical1 = distance(eye[1], eye[5])
    vertical2 = distance(eye[2], eye[4])
    horizontal = distance(eye[0], eye[3])

    if horizontal < 1e-6:
        return float("nan")

    return (vertical1 + vertical2) / (2 * horizontal)


def get_points(landmarks, indices, width, height):
    return np.array([
        (landmarks[i][0] * width, landmarks[i][1] * height)
        for i in indices
    ])


class PicoSignal:
    """Send a heartbeat on one GPIO while drowsiness is being detected."""

    def __init__(self, pin):
        from gpiozero import OutputDevice

        self.output = OutputDevice(pin, initial_value=False)
        self.next_toggle = None

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        try:
            self.stop()
        finally:
            self.output.close()

    def stop(self):
        self.output.off()
        self.next_toggle = None

    def update(self, active):
        if not active:
            if self.next_toggle is not None:
                self.stop()
            return

        now = time.monotonic()
        if self.next_toggle is None or now >= self.next_toggle:
            self.output.toggle()
            self.next_toggle = now + 0.20


def monitor(camera_selection, pico_signal, tracker):
    download_model()

    cap = open_camera(camera_selection)
    closed_since = None
    warning_active = False
    episodes = 0

    previous_time = time.monotonic()
    previous_timestamp = -1
    fps = 0

    try:
        create_window()

        with LandmarkWorker(MODEL_PATH, WINDOW_WIDTH, WINDOW_HEIGHT) as detector:

            while True:
                ret, frame = cap.read()

                if not ret:
                    raise RuntimeError("카메라에서 영상을 받지 못했습니다.")

                frame = cv2.flip(frame, 1)

                # 카메라 해상도와 관계없이 창 크기 유지
                frame = cv2.resize(
                    frame,
                    (WINDOW_WIDTH, WINDOW_HEIGHT)
                )

                height, width = frame.shape[:2]

                rgb_frame = cv2.cvtColor(
                    frame, cv2.COLOR_BGR2RGB
                )

                current_time = time.monotonic()

                timestamp = max(
                    int(current_time * 1000),
                    previous_timestamp + 1
                )

                previous_timestamp = timestamp

                landmarks = detector.detect(rgb_frame, timestamp)

                delta = current_time - previous_time

                if delta > 0:
                    fps = 0.9 * fps + 0.1 / delta

                if delta > 0.5:
                    closed_since = None

                previous_time = current_time

                status = "NO FACE"
                face_position = None
                color = (160, 160, 160)

                closed_duration = 0.0
                left_ear = float("nan")
                right_ear = float("nan")

                if landmarks:
                    left_eye = get_points(
                        landmarks, LEFT_EYE, width, height
                    )

                    right_eye = get_points(
                        landmarks, RIGHT_EYE, width, height
                    )

                    left_ear = calculate_ear(left_eye)
                    right_ear = calculate_ear(right_eye)

                    valid_ear = (
                        np.isfinite(left_ear)
                        and np.isfinite(right_ear)
                    )

                    left_closed = left_ear < EAR_THRESHOLD
                    right_closed = right_ear < EAR_THRESHOLD

                    # 양쪽 눈의 상태를 독립적으로 판단
                    if not valid_ear:
                        status = "INVALID EAR"
                        closed_since = None

                    elif left_closed and right_closed:

                        if closed_since is None:
                            closed_since = current_time

                        closed_duration = (
                            current_time - closed_since
                        )

                        if closed_duration >= DROWSY_TIME:
                            status = "DROWSY"
                            color = (0, 0, 255)

                        else:
                            status = "EYES CLOSED"
                            color = (0, 200, 255)

                    elif left_closed or right_closed:
                        status = "ONE EYE CLOSED"
                        color = (255, 180, 0)

                        closed_since = None

                    else:
                        status = "AWAKE"
                        color = (0, 255, 0)

                        closed_since = None

                    # 눈마다 개별 상태에 따른 색상 표시
                    for eye, ear in (
                        (left_eye, left_ear),
                        (right_eye, right_ear)
                    ):
                        if not np.isfinite(ear):
                            eye_color = (160, 160, 160)
                        elif ear < EAR_THRESHOLD:
                            eye_color = (0, 0, 255)
                        else:
                            eye_color = (0, 255, 0)

                        cv2.polylines(
                            frame,
                            [eye.astype(np.int32)],
                            True,
                            eye_color,
                            2
                        )

                    # 얼굴 영역 표시
                    face_points = np.array([
                        (int(x * width), int(y * height))
                        for x, y in landmarks
                    ])

                    x1, y1 = np.min(face_points, axis=0)
                    x2, y2 = np.max(face_points, axis=0)

                    x1 = max(0, x1)
                    y1 = max(0, y1)
                    x2 = min(width - 1, x2)
                    y2 = min(height - 1, y2)

                    # Undo the display mirror for the physical pan coordinate.
                    face_position = (1.0 - (x1 + x2) / width, (y1 + y2) / height - 1.0)

                    cv2.rectangle(
                        frame,
                        (x1, y1),
                        (x2, y2),
                        color,
                        2
                    )

                else:
                    closed_since = None

                drowsy = status == "DROWSY"
                if pico_signal is not None:
                    pico_signal.update(drowsy)
                if drowsy != warning_active:
                    if drowsy:
                        episodes += 1
                    warning_active = drowsy
                    print(f"[H2WAKE] DROWSY {'ON' if drowsy else 'OFF'}", flush=True)
                if tracker is not None:
                    tracker.send(status, face_position, episodes)

                left_text = (
                    f"{left_ear:.3f}"
                    if np.isfinite(left_ear) else "N/A"
                )

                right_text = (
                    f"{right_ear:.3f}"
                    if np.isfinite(right_ear) else "N/A"
                )

                texts = [
                    ("H2WAKE", (255, 255, 255)),
                    (f"STATUS: {status}", color),
                    (f"LEFT EAR: {left_text}", (255, 255, 255)),
                    (f"RIGHT EAR: {right_text}", (255, 255, 255)),
                    (f"CLOSED: {closed_duration:.1f}s",
                     (255, 255, 255)),
                    (f"FPS: {fps:.1f}", (255, 255, 255))
                ]

                for i, (text, text_color) in enumerate(texts):
                    cv2.putText(
                        frame,
                        text,
                        (15, 30 + i * 27),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.6,
                        text_color,
                        2
                    )

                cv2.imshow(WINDOW_NAME, frame)

                key = cv2.waitKey(1) & 0xFF

                # Q 또는 ESC 키로 종료
                if key in (ord("q"), 27):
                    break

                # X 버튼으로 종료
                try:
                    if cv2.getWindowProperty(
                        WINDOW_NAME,
                        cv2.WND_PROP_VISIBLE
                    ) < 1:
                        break

                except cv2.error:
                    break

    finally:
        try:
            if tracker is not None:
                tracker.send("STOPPED", None, episodes)
            if pico_signal is not None:
                pico_signal.stop()
        finally:
            cap.release()
            cv2.destroyAllWindows()
            print("[H2WAKE] Program terminated.")


def main():
    parser = argparse.ArgumentParser(description="H2WAKE eye closure monitor")
    parser.add_argument("--camera", default="auto", help="auto, csi, or a USB camera index")
    parser.add_argument("--gpio", type=int, metavar="BCM", help="Output GPIO (BCM) to the Pico")
    parser.add_argument("--pico-port", help="Pico H UART device (Pi 4B: /dev/serial0)")
    args = parser.parse_args()
    if args.camera not in ("auto", "csi") and not args.camera.isdecimal():
        parser.error("--camera must be auto, csi, or a non-negative camera index")
    if args.gpio is not None and not 0 <= args.gpio <= 27:
        parser.error("--gpio must be a BCM number between 0 and 27")

    try:
        with ExitStack() as devices:
            pico_signal = None
            if args.gpio is not None:
                pico_signal = devices.enter_context(PicoSignal(args.gpio))
            tracker = None
            if args.pico_port:
                tracker = PicoTracker(args.pico_port)
                devices.callback(tracker.close)
            if pico_signal is None and tracker is None:
                print("[H2WAKE] Preview mode. No Pico output configured.", flush=True)

            download_model()
            monitor(args.camera, pico_signal, tracker)
    except KeyboardInterrupt:
        return 0
    except Exception as error:
        print(f"[H2WAKE] {error}", file=sys.stderr)
        return 1

    return 0


if __name__ == "__main__":
    sys.exit(main())
