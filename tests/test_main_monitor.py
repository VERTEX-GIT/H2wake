"""Pi main loop (main.Monitor) with fake camera, inference and outputs.

Needs OpenCV + NumPy (present on the Pi; skipped elsewhere if missing).
"""

import logging
import unittest

try:
    import numpy as np
    import main
except ImportError as error:  # pragma: no cover
    main = None
    SKIP = str(error)

from drowsiness import LEFT_EYE, RIGHT_EYE
from h2wake_config import Settings
from landmarks import InferenceError, InferenceUnavailable


def face(opening):
    """478 normalised points; eyes with the given vertical opening."""
    points = [[0.4 + (i % 10) * 0.02, 0.3 + (i // 50) * 0.04] for i in range(478)]
    for indices, cx in ((LEFT_EYE, 0.6), (RIGHT_EYE, 0.4)):
        p0, p1, p2, p3, p4, p5 = indices
        points[p0] = [cx - 0.05, 0.4]
        points[p3] = [cx + 0.05, 0.4]
        points[p1] = [cx - 0.02, 0.4 - opening]
        points[p2] = [cx + 0.02, 0.4 - opening]
        points[p5] = [cx - 0.02, 0.4 + opening]
        points[p4] = [cx + 0.02, 0.4 + opening]
    return points


class FakeInference:
    status = "OK"
    restarts = 0

    def __init__(self):
        self.next = []

    def detect(self, rgb, ts):
        item = self.next.pop(0) if self.next else []
        if isinstance(item, Exception):
            raise item
        return item

    def take_average_ms(self):
        return 0.0


class FakeSignal:
    beating = False

    def __init__(self):
        self.calls = []

    def update(self, active):
        self.calls.append(active)


class FakeTracker:
    def __init__(self):
        self.targets = []
        self.no_face = 0
        self.stats = {"sent": 0, "errors": 0, "reconnects": 0}

    def send_target(self, x, y):
        self.targets.append((x, y))

    def send_no_face(self, force=False):
        self.no_face += 1

    def poll(self):
        pass

    def describe(self):
        return "OK"


class FakeCamera:
    error = "unplugged"
    reopens = 0
    age = 99.0

    def __init__(self, monitor_ref, calls):
        self.monitor_ref = monitor_ref
        self.calls = calls

    def read(self, after, timeout):
        self.calls -= 1
        if self.calls <= 0:
            self.monitor_ref[0].stop_requested = True
        return None, after


@unittest.skipIf(main is None, "OpenCV/NumPy not installed")
class MonitorTest(unittest.TestCase):
    def setUp(self):
        logging.getLogger("test.main").setLevel(logging.CRITICAL)
        self.settings = Settings(headless=True, ear_threshold=0.2, drowsy_time=1.0)
        self.inference = FakeInference()
        self.signal = FakeSignal()
        self.tracker = FakeTracker()
        self.monitor = main.Monitor(self.settings, logging.getLogger("test.main"), None,
                                    self.inference, self.signal, self.tracker)
        self.frame = np.zeros((480, 640, 3), dtype=np.uint8)

    def feed(self, item, t):
        self.inference.next.append(item)
        self.monitor.process(self.frame, t)

    def test_drowsy_drives_fan_and_tracking(self):
        for i in range(15):
            self.feed(face(0.002), i * 0.1)
        self.assertTrue(self.monitor.warning_active)
        self.assertTrue(self.signal.calls[-1])
        self.assertTrue(self.tracker.targets)
        self.feed(face(0.03), 1.6)          # eyes open again
        self.assertFalse(self.monitor.warning_active)
        self.assertFalse(self.signal.calls[-1])

    def test_inference_error_forces_safe_state(self):
        for i in range(15):
            self.feed(face(0.002), i * 0.1)
        self.assertTrue(self.monitor.warning_active)
        self.feed(InferenceError("worker died"), 1.6)
        self.assertFalse(self.monitor.warning_active)
        self.assertFalse(self.signal.calls[-1])
        self.assertGreater(self.tracker.no_face, 0)
        self.assertIsNone(self.monitor.detector.closed_since)
        self.feed(InferenceUnavailable("restarting"), 1.7)
        self.assertFalse(self.signal.calls[-1])
        self.feed(face(0.03), 1.8)
        self.assertIsNone(self.monitor.safe_reason)   # recovered

    def test_no_face_sends_no_face(self):
        self.feed([], 0.0)
        self.assertEqual(self.tracker.no_face, 1)
        self.assertFalse(self.signal.calls[-1])

    def test_camera_loss_forces_safe_state(self):
        ref = [self.monitor]
        self.monitor.camera = FakeCamera(ref, calls=3)
        self.monitor.warning_active = True
        self.monitor.run()
        self.assertIn("camera", self.monitor.safe_reason)
        self.assertFalse(self.monitor.warning_active)
        self.assertFalse(self.signal.calls[-1])


if __name__ == "__main__":
    unittest.main()
