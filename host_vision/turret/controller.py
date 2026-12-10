"""Search and track behaviour, independent of the window. No firing control."""
from dataclasses import replace

from .config import CameraConfig, DetectConfig
from .geometry import aim_angles
from .pipeline import Tracker
from .settings import Settings

# Pan follows the target so the sniper camera stays on it. The tracker shifts its
# background with each pan move, so moving no longer blinds it. Smaller errors
# than this are left alone to save the servos from constant tiny moves.
PAN_DEADBAND_DEG = 0.3
# Velocity from the first few measurements is too rough to extrapolate.
MIN_HITS_FOR_LEAD = 5


class Controller:
    def __init__(self, link, cam=CameraConfig(), det=DetectConfig(), settings=None):
        self.link, self.cam, self.det = link, cam, det
        self.settings = settings or Settings()
        self.det = replace(det, max_depth_m=self.settings.max_distance_m)
        self.stop()

    def _reset(self, state):
        self.state = state
        self.tracker = Tracker(self.cam, self.det)
        self.hold_pan = None
        self.lost_s = 0.0
        self.target = None
        self.aim_point = None  # where the target is expected to be (world x, y, z)

    def apply_settings(self):
        """Call after changing self.settings."""
        self.det = replace(self.det, max_depth_m=self.settings.max_distance_m)
        self.tracker.det = self.tracker.left.cfg = self.tracker.right.cfg = self.det

    def stop(self):
        self._reset("IDLE")
        self.link.stop()

    def search(self):
        self._reset("SEARCH")
        self.link.search()

    def manual(self, pan, tilt):
        self._reset("MANUAL")
        self.manual_aim = (pan, tilt)
        self.link.aim(pan, tilt)

    def step(self, left, right, dt):
        """Process one stereo pair. Returns the turret status."""
        status = self.link.status()  # also keeps the link alive
        if self.state == "MANUAL":
            self.link.aim(*self.manual_aim)
        if self.state not in ("SEARCH", "TRACK") or left is None or right is None:
            return status
        self.target = self.tracker.process(left, right, status, dt)
        self.aim_point = None
        if self.target:
            pan, tilt, range_m = self.target
            state = self.tracker.kf.x
            self.aim_point = state[:3].copy()
            if self.tracker.hits >= MIN_HITS_FOR_LEAD:
                self.aim_point += state[3:] * self.settings.lead_s(range_m)
                pan, tilt, _ = aim_angles(self.aim_point)
            if self.state == "SEARCH":
                self.state, self.hold_pan = "TRACK", status.pan
            if abs(pan - self.hold_pan) > PAN_DEADBAND_DEG:
                self.hold_pan = pan
            self.lost_s = 0.0
            self.link.aim(self.hold_pan, tilt)
        elif self.state == "TRACK":
            # Relearning the background after a big jump does not count as lost.
            if self.tracker.seeing_s > 1.0:
                self.lost_s += dt
            if self.lost_s > 1.5:
                self.search()
            else:
                self.link.aim(self.hold_pan, status.tilt)
        return status
