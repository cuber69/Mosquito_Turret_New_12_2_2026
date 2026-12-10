"""Fail-closed decision logic. It only returns a verdict; it drives no output."""
import math
from dataclasses import dataclass

from .config import ABORT_CLASSES, ENGAGE_CLASSES, InterlockConfig


@dataclass(frozen=True)
class Detection:
    label: str
    confidence: float
    on_target: bool = False  # box covers the aim point


class SafetyInterlock:
    def __init__(self, model_classes, cfg=InterlockConfig()):
        missing = (ABORT_CLASSES | ENGAGE_CLASSES) - set(model_classes)
        if missing:
            # A model that cannot see "person" can never abort on one.
            raise ValueError(f"model lacks required classes: {sorted(missing)}")
        self.cfg = cfg
        self.streak = 0
        self.abort_until = -math.inf

    def evaluate(self, detections, *, now, frame_time, armed, aim_error_deg, range_m):
        """Return (permitted, reason). `detections=None` means the classifier failed."""
        reason = self._reject(detections, now, frame_time, armed, aim_error_deg, range_m)
        if reason:
            self.streak = 0
            return False, reason
        self.streak += 1
        if self.streak < self.cfg.consecutive_frames:
            return False, "confirming"
        return True, "permitted"

    def _reject(self, detections, now, frame_time, armed, aim_error_deg, range_m):
        c = self.cfg
        if detections is None:
            return "classifier failed"
        # Checked first, so an abort latches even while disarmed or off target.
        if any(d.label in ABORT_CLASSES and not d.confidence < c.abort_confidence
               for d in detections):
            self.abort_until = now + c.abort_hold_s
        if now < self.abort_until:
            return "hard abort"
        if armed is not True:
            return "not armed"
        if not 0 <= now - frame_time <= c.max_frame_age_s:
            return "stale frame"
        if not 0 <= aim_error_deg <= c.max_aim_error_deg:
            return "not aimed"
        if not c.min_range_m <= range_m <= c.max_range_m:
            return "out of range"
        targets = [d for d in detections if d.on_target]
        if not targets:
            return "nothing on target"
        if not all(d.label in ENGAGE_CLASSES and c.engage_confidence <= d.confidence <= 1
                   for d in targets):
            return "target uncertain"
        return None
