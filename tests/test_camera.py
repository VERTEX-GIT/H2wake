"""Camera thread: open failures, read failures, reopen, stall timeout."""

import logging
import threading
import time
import unittest

import camera
from camera import CameraStream


class FakeCapture:
    def __init__(self, script):
        self.script = script  # list of True/False results, then True forever
        self.released = False

    def read(self):
        time.sleep(0.002)
        ok = self.script.pop(0) if self.script else True
        return ok, ("frame" if ok else None)

    def release(self):
        self.released = True


class Opener:
    def __init__(self, fail_opens=0, scripts=None):
        self.fail_opens = fail_opens
        self.scripts = scripts or []
        self.captures = []

    def __call__(self, selection, width, height):
        if self.fail_opens:
            self.fail_opens -= 1
            raise RuntimeError("camera 0 cannot be opened")
        cap = FakeCapture(self.scripts.pop(0) if self.scripts else [])
        self.captures.append(cap)
        return cap


class CameraStreamTest(unittest.TestCase):
    def setUp(self):
        logging.getLogger("test.camera").setLevel(logging.CRITICAL)
        self.saved = CameraStream.BACKOFF
        CameraStream.BACKOFF = (0.01,)

    def tearDown(self):
        CameraStream.BACKOFF = self.saved

    def stream(self, opener):
        return CameraStream("0", 640, 480, opener=opener, logger=logging.getLogger("test.camera"))

    def test_open_retry_then_frames(self):
        opener = Opener(fail_opens=3)
        with self.stream(opener) as cam:
            frame, seq = cam.read(0, timeout=2)
            self.assertEqual(frame, "frame")
            self.assertGreater(seq, 0)
            self.assertIsNone(cam.error)

    def test_read_failures_trigger_reopen(self):
        opener = Opener(scripts=[[True] + [False] * 10, []])
        with self.stream(opener) as cam:
            seq = 0
            deadline = time.monotonic() + 3
            while len(opener.captures) < 2 and time.monotonic() < deadline:
                _, seq = cam.read(seq, timeout=0.1)
            self.assertEqual(len(opener.captures), 2)
            self.assertTrue(opener.captures[0].released)
            frame, _ = cam.read(seq, timeout=2)
            self.assertEqual(frame, "frame")
            self.assertGreaterEqual(cam.reopens, 1)

    def test_stalled_camera_times_out_without_blocking(self):
        gate = threading.Event()

        class Stuck(FakeCapture):
            def read(self):
                gate.wait(5)
                return False, None

        with self.stream(lambda *a: Stuck([])) as cam:
            started = time.monotonic()
            frame, seq = cam.read(0, timeout=0.2)
            self.assertIsNone(frame)
            self.assertLess(time.monotonic() - started, 1)
            self.assertEqual(cam.age, float("inf"))
            gate.set()

    def test_csi_requested_without_picamera(self):
        if camera.sys.platform == "linux":
            self.skipTest("only meaningful off the Pi")
        with self.assertRaises(RuntimeError):
            camera.open_camera("csi", 640, 480)


if __name__ == "__main__":
    unittest.main()
