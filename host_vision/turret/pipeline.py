"""Stereo frames -> tracked world position -> aim angles."""
from .geometry import aim_angles, camera_to_world, pan_homography
from .kalman import KalmanFilter3D
from .vision import BackgroundSubtractor, triangulate

# Pan moves up to this size per frame are compensated by shifting the background.
# Bigger jumps (and the motion blur they cause) restart background learning.
MAX_SHIFT_DEG = 5.0  # the firmware slews at most 120 deg/s: 4 deg a frame at 30 fps
# If more than this fraction of the image looks changed after a shift, the shift was
# wrong (bad calibration, or a nearby background seen with parallax): start again.
MAX_CHANGED_AFTER_SHIFT = 0.0003  # about 280 pixels of a 1280x720 image


class Tracker:
    def __init__(self, cam, det, max_missed=5, gate_m=0.5):
        self.cam, self.det = cam, det
        self.left, self.right = BackgroundSubtractor(det), BackgroundSubtractor(det)
        self.max_missed, self.gate_m = max_missed, gate_m
        self.kf = None
        self.missed = 0
        self.hits = 0  # measurements in the current track
        self.last_pan = None
        self.seeing_s = 0.0  # time since background learning last restarted

    def restart(self):
        """Forget the background, e.g. after the cameras jumped."""
        self.left.reset()
        self.right.reset()
        self.seeing_s = 0.0

    def process(self, left, right, status, dt):
        """Return (pan, tilt, range) for the current target, or None."""
        # Only pan moves these cameras, so tilt motion does not matter.
        moved = 0.0 if self.last_pan is None else abs(status.pan - self.last_pan)
        if self.last_pan is None or moved > MAX_SHIFT_DEG:
            self.restart()
        shifted = 0 < moved <= MAX_SHIFT_DEG
        if shifted:
            # The background is still valid once moved with the view.
            # Ignores the parallax of the right camera, which is off the pan axis.
            shift = pan_homography(self.last_pan, status.pan, self.cam)
            self.left.shift(shift)
            self.right.shift(shift)
        self.last_pan = status.pan
        self.seeing_s += dt
        predicted = self.kf.predict(dt) if self.kf else None
        blobs = self.left.detect(left), self.right.detect(right)
        if shifted and max(self.left.changed, self.right.changed) > MAX_CHANGED_AFTER_SHIFT:
            self.restart()
            blobs = [], []
        points = [camera_to_world(p, status.pan, self.cam.pitch_deg) for p in
                  triangulate(*blobs, self.cam, self.det)]
        if points and predicted is not None:
            best = min(points, key=lambda p: ((p - predicted) ** 2).sum())
            points = [best] if ((best - predicted) ** 2).sum() <= self.gate_m**2 else []
        if points:
            self.missed = 0
            if self.kf is None:
                self.kf = KalmanFilter3D(points[0])
                self.hits = 1
                return aim_angles(points[0])
            self.hits += 1
            return aim_angles(self.kf.update(points[0]))
        self.missed += 1
        if self.missed > self.max_missed:
            self.kf = None
        return None  # never aim from a prediction alone
