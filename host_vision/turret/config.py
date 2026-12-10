"""Host settings. PLACEHOLDER values must be measured on real hardware."""
from dataclasses import dataclass


@dataclass(frozen=True)
class CameraConfig:
    width: int = 1280
    height: int = 720
    focal_px: float = 640.0      # PLACEHOLDER: 90 degree lens; calibrate
    cx: float = 640.0            # PLACEHOLDER
    cy: float = 360.0            # PLACEHOLDER
    baseline_m: float = 0.18     # from spec; confirm by calibration
    pitch_deg: float = 15.0      # PLACEHOLDER: upward tilt of the stereo rig


@dataclass(frozen=True)
class DetectConfig:
    learning_rate: float = 0.05
    threshold: float = 25.0
    min_area: int = 4
    max_area: int = 2000
    warmup_frames: int = 15
    max_row_diff: float = 2.0    # assumes rectified images
    min_depth_m: float = 0.3     # PLACEHOLDER
    max_depth_m: float = 5.0     # PLACEHOLDER


@dataclass(frozen=True)
class InterlockConfig:
    engage_confidence: float = 0.85   # PLACEHOLDER: set from validation data
    abort_confidence: float = 0.20    # deliberately low
    consecutive_frames: int = 5
    abort_hold_s: float = 3.0
    max_frame_age_s: float = 0.2
    max_aim_error_deg: float = 1.0
    min_range_m: float = 0.5          # PLACEHOLDER
    max_range_m: float = 3.0          # PLACEHOLDER


ENGAGE_CLASSES = frozenset({"mosquito", "midge", "lovebug", "wasp"})
ABORT_CLASSES = frozenset({"person", "animal", "bee", "dragonfly", "cicada"})
