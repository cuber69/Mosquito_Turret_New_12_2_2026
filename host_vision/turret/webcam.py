"""Webcam test mode: one fixed camera, no depth, simulated turret only."""
from dataclasses import replace

import numpy as np

from .config import DetectConfig
from .kalman import KalmanFilter
from .vision import BackgroundSubtractor

HFOV_DEG = 65.0  # rough guess for a laptop webcam
# Positions are tracked as fractions of the image width.
GATE = 0.15        # a blob further than this from the prediction is something else
MAX_MISSED = 8     # frames to hold the aim before the target counts as lost
ACCEL_STD = 3.0    # how sharply the target may change speed (widths/s^2)
MEAS_STD = 0.02    # jitter of a blob centre (widths)


class WebcamTracker:
    def __init__(self, link):
        self.link = link
        # Small enough for a real mosquito close to the webcam, large enough to skip
        # most webcam noise. It starts on the largest moving thing, then sticks to it.
        self.subtractor = BackgroundSubtractor(
            replace(DetectConfig(), min_area=40, max_area=150000))
        self.stop()

    def _forget(self):
        self.pixel, self.kf, self.missed, self.last_aim = None, None, 0, None

    def stop(self):
        self.state = "IDLE"
        self._forget()
        self.link.stop()

    def search(self):
        self.state = "WEBCAM TRACK"
        self._forget()
        self.subtractor.reset()

    def manual(self, pan, tilt):
        self.state = "MANUAL"
        self._forget()
        self.manual_aim = (pan, tilt)
        self.link.aim(pan, tilt)

    def step(self, gray, dt=1 / 30):
        status = self.link.status()
        if self.state == "MANUAL":
            self.link.aim(*self.manual_aim)
        elif self.state == "WEBCAM TRACK":
            self._track(gray, dt, status)
        return status

    def _track(self, gray, dt, status):
        height, width = gray.shape
        points = [np.array([u, v]) / width
                  for u, v, _ in sorted(self.subtractor.detect(gray), key=lambda b: -b[2])]
        chosen = None
        if self.kf is None:
            chosen = points[0] if points else None  # start on the largest
        else:
            predicted = self.kf.predict(dt)
            near = [p for p in points if np.linalg.norm(p - predicted) <= GATE]
            if near:  # keep following the same thing
                chosen = min(near, key=lambda p: np.linalg.norm(p - predicted))
        if chosen is not None:
            if self.kf is None:
                self.kf = KalmanFilter(chosen, accel_std=ACCEL_STD, meas_std=MEAS_STD)
            else:
                self.kf.update(chosen)
            self.missed = 0
            u, v = np.clip(self.kf.x[:2] * width, 0, [width - 1, height - 1])
            self.pixel = (float(u), float(v))
            focal = width / 2 / np.tan(np.radians(HFOV_DEG / 2))
            x, y = u - width / 2, v - height / 2
            self.last_aim = (90 + np.degrees(np.arctan2(x, focal)),
                             np.degrees(np.arctan2(-y, np.hypot(x, focal))))
        elif self.kf is not None:
            self.missed += 1
            if self.missed > MAX_MISSED:
                self._forget()
        # Hold the last aim through short gaps; never aim at a prediction.
        self.link.aim(*(self.last_aim or (status.pan, status.tilt)))
