"""Inference worker: start/frame timeouts, crashes, restarts."""

import logging
import sys
import time
import unittest
from pathlib import Path

from tests.helpers import Clock
from landmarks import (InferenceError, InferenceTimeout, InferenceUnavailable, LandmarkWorker,
                       ResilientLandmarker)

FAKE = str(Path(__file__).with_name("fake_worker.py"))
FRAME = bytes(4 * 3 * 3)


def command(*mode):
    return [sys.executable, FAKE, *[str(m) for m in mode]]


def worker(*mode, start_timeout=5.0, timeout=1.0):
    return LandmarkWorker("unused", 4, 3, start_timeout=start_timeout, timeout=timeout,
                          command=command(*mode))


class WorkerTest(unittest.TestCase):
    def test_normal(self):
        with worker("ok") as w:
            self.assertEqual(w.detect(FRAME, 1), [[0.25, 0.5], [0.75, 0.5]])
            self.assertEqual(w.detect(FRAME, 2), [[0.25, 0.5], [0.75, 0.5]])

    def test_start_timeout(self):
        w = worker("never_ready", start_timeout=0.5)
        started = time.monotonic()
        with self.assertRaises(InferenceTimeout):
            w.start()
        self.assertLess(time.monotonic() - started, 4)
        self.assertFalse(w.alive)

    def test_exit_during_start(self):
        with self.assertRaises(InferenceError) as ctx:
            worker("exit_start").start()
        self.assertIn("exit code 3", str(ctx.exception))

    def test_hang_is_killed(self):
        w = worker("hang", 1, timeout=0.5)
        w.start()
        w.detect(FRAME, 1)
        process = w.process
        started = time.monotonic()
        with self.assertRaises(InferenceTimeout):
            w.detect(FRAME, 2)
        self.assertLess(time.monotonic() - started, 3)
        self.assertIsNotNone(process.poll())  # really dead

    def test_crash_mid_run(self):
        w = worker("crash", 1)
        w.start()
        w.detect(FRAME, 1)
        with self.assertRaises(InferenceError):
            w.detect(FRAME, 2)
        self.assertFalse(w.alive)

    def test_error_reply_keeps_worker(self):
        with worker("error", 2) as w:
            w.detect(FRAME, 1)
            with self.assertRaises(InferenceError):
                w.detect(FRAME, 2)
            self.assertTrue(w.alive)
            self.assertEqual(len(w.detect(FRAME, 3)), 2)

    def test_wrong_frame_size(self):
        with worker("ok") as w:
            with self.assertRaises(InferenceError):
                w.detect(b"123", 1)
            self.assertTrue(w.alive)


class ResilientTest(unittest.TestCase):
    def setUp(self):
        logging.getLogger("test.inference").setLevel(logging.CRITICAL)

    def make(self, *mode, timeout=0.5):
        clock = Clock()
        r = ResilientLandmarker("unused", 4, 3, start_timeout=5, timeout=timeout,
                                command=command(*mode), clock=clock,
                                logger=logging.getLogger("test.inference"))
        return r, clock

    def test_restart_after_hang_with_backoff(self):
        r, clock = self.make("hang", 2)
        try:
            r.detect(FRAME, 1)
            r.detect(FRAME, 2)
            with self.assertRaises(InferenceTimeout):
                r.detect(FRAME, 3)
            self.assertEqual(r.status, "RESTARTING")
            with self.assertRaises(InferenceUnavailable):   # during back-off
                r.detect(FRAME, 4)
            clock.advance(1.1)
            self.assertEqual(len(r.detect(FRAME, 5)), 2)      # new worker
            self.assertEqual(r.status, "OK")
            self.assertEqual(r.restarts, 1)
        finally:
            r.close()

    def test_backoff_grows_when_start_keeps_failing(self):
        r, clock = self.make("exit_start")
        delays = []
        for _ in range(4):
            with self.assertRaises(InferenceUnavailable):
                r.detect(FRAME, 1)
            delays.append(r.next_start - clock())
            clock.advance(delays[-1] + 0.01)
        self.assertEqual(delays, [1.0, 2.0, 5.0, 10.0])


if __name__ == "__main__":
    unittest.main()
