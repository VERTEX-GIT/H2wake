"""EAR calculation and drowsiness timing."""

import math
import unittest

from drowsiness import (AWAKE, DROWSY, EYES_CLOSED, INVALID_EAR, NO_FACE, ONE_EYE_CLOSED,
                        DrowsinessDetector, calculate_ear)


def eye(opening):
    """Six points of an eye 10 wide with the given vertical opening."""
    return [(0, 0), (3, opening), (7, opening), (10, 0), (7, -0), (3, -0)]


class EarTest(unittest.TestCase):
    def test_values(self):
        self.assertAlmostEqual(calculate_ear(eye(3)), 0.3)
        self.assertAlmostEqual(calculate_ear(eye(1)), 0.1)

    def test_degenerate(self):
        self.assertTrue(math.isnan(calculate_ear([(0, 0)] * 6)))


class DetectorTest(unittest.TestCase):
    def run_closed(self, det, start, seconds, ear=0.1, step=0.1):
        t = start
        result = None
        while t <= start + seconds + 1e-9:
            result = det.update(ear, ear, t)
            t += step
        return result, t

    def test_drowsy_after_configured_time(self):
        det = DrowsinessDetector(ear_threshold=0.2, drowsy_time=1.5)
        result, _ = self.run_closed(det, 0, 1.4)
        self.assertEqual(result.status, EYES_CLOSED)
        result, _ = self.run_closed(det, 1.5, 0)
        self.assertEqual(result.status, DROWSY)
        self.assertTrue(result.drowsy)

    def test_custom_threshold_and_time(self):
        det = DrowsinessDetector(ear_threshold=0.15, drowsy_time=0.5)
        self.assertEqual(det.update(0.18, 0.18, 0).status, AWAKE)
        det.update(0.1, 0.1, 1.0)
        self.assertEqual(det.update(0.1, 0.1, 1.5).status, DROWSY)

    def test_opening_eyes_resets(self):
        det = DrowsinessDetector()
        self.run_closed(det, 0, 1.0)
        self.assertEqual(det.update(0.3, 0.3, 1.1).status, AWAKE)
        result, _ = self.run_closed(det, 1.2, 1.0)
        self.assertEqual(result.status, EYES_CLOSED)

    def test_one_eye_and_invalid(self):
        det = DrowsinessDetector()
        self.assertEqual(det.update(0.1, 0.3, 0).status, ONE_EYE_CLOSED)
        self.assertEqual(det.update(float("nan"), 0.3, 0.1).status, INVALID_EAR)
        self.assertEqual(det.no_face(0.2).status, NO_FACE)

    def test_frame_gap_restarts_timer(self):
        det = DrowsinessDetector(max_gap=0.5)
        self.run_closed(det, 0, 1.0)
        result = det.update(0.1, 0.1, 2.0)  # 1 s gap (e.g. inference restart)
        self.assertEqual(result.status, EYES_CLOSED)
        self.assertAlmostEqual(result.closed_duration, 0.0)

    def test_reset(self):
        det = DrowsinessDetector(drowsy_time=0.5)
        self.run_closed(det, 0, 0.4)
        det.reset()
        self.assertEqual(det.update(0.1, 0.1, 0.5).status, EYES_CLOSED)


if __name__ == "__main__":
    unittest.main()
