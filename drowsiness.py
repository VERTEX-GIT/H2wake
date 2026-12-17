"""Eye-closure (EAR) drowsiness decision.  Runs on the Pi.

Same rules as the original main.py, made configurable and testable:
both eyes below the EAR threshold for `drowsy_time` seconds -> DROWSY.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

LEFT_EYE = [362, 385, 387, 263, 373, 380]
RIGHT_EYE = [33, 160, 158, 133, 153, 144]

NO_FACE = "NO FACE"
INVALID_EAR = "INVALID EAR"
DROWSY = "DROWSY"
EYES_CLOSED = "EYES CLOSED"
ONE_EYE_CLOSED = "ONE EYE CLOSED"
AWAKE = "AWAKE"


def _distance(p1, p2) -> float:
    return math.hypot(p1[0] - p2[0], p1[1] - p2[1])


def calculate_ear(eye) -> float:
    """Eye aspect ratio from six (x, y) points; NaN when degenerate."""
    vertical1 = _distance(eye[1], eye[5])
    vertical2 = _distance(eye[2], eye[4])
    horizontal = _distance(eye[0], eye[3])
    if horizontal < 1e-6:
        return float("nan")
    return (vertical1 + vertical2) / (2 * horizontal)


@dataclass
class Assessment:
    status: str
    closed_duration: float = 0.0

    @property
    def drowsy(self) -> bool:
        return self.status == DROWSY


class DrowsinessDetector:
    def __init__(self, ear_threshold: float = 0.20, drowsy_time: float = 1.5,
                 max_gap: float = 0.5):
        self.ear_threshold = ear_threshold
        self.drowsy_time = drowsy_time
        self.max_gap = max_gap          # longer frame gaps restart the timer
        self.closed_since: float | None = None
        self.previous: float | None = None

    def reset(self) -> None:
        self.closed_since = None

    def _gap(self, now: float) -> None:
        if self.previous is not None and now - self.previous > self.max_gap:
            self.closed_since = None
        self.previous = now

    def no_face(self, now: float) -> Assessment:
        self._gap(now)
        self.closed_since = None
        return Assessment(NO_FACE)

    def update(self, left_ear: float, right_ear: float, now: float) -> Assessment:
        self._gap(now)
        if not (math.isfinite(left_ear) and math.isfinite(right_ear)):
            self.closed_since = None
            return Assessment(INVALID_EAR)
        left_closed = left_ear < self.ear_threshold
        right_closed = right_ear < self.ear_threshold
        if left_closed and right_closed:
            if self.closed_since is None:
                self.closed_since = now
            duration = now - self.closed_since
            return Assessment(DROWSY if duration >= self.drowsy_time else EYES_CLOSED, duration)
        self.closed_since = None
        return Assessment(ONE_EYE_CLOSED if (left_closed or right_closed) else AWAKE)
