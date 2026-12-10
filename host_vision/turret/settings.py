"""User-adjustable values, saved between runs."""
import json
import math
import os
from dataclasses import asdict, dataclass, fields
from pathlib import Path

# name: (label, lowest, highest)
LIMITS = {
    "aim_ahead_ms": ("Aim ahead (ms)", 0, 300),
    "salt_speed_mps": ("Salt speed (m/s, 0 = ignore)", 0, 500),
    "pressure_psi": ("Regulator psi (note only)", 0, 200),
    "max_distance_m": ("Max tracking distance (m)", 0.5, 5),
}


@dataclass
class Settings:
    aim_ahead_ms: float = 50.0     # camera + PC + servo delay; measure on hardware
    salt_speed_mps: float = 0.0    # measured average speed; adds flight time to the lead
    pressure_psi: float = 0.0      # recorded only: controls nothing
    max_distance_m: float = 5.0

    def set(self, name, value):
        """Raise ValueError for anything that is not a number inside the limits."""
        label, low, high = LIMITS[name]
        number = float(value)
        if not (math.isfinite(number) and low <= number <= high):
            raise ValueError(f"{label} must be between {low} and {high}")
        setattr(self, name, number)

    def lead_s(self, range_m):
        flight = range_m / self.salt_speed_mps if self.salt_speed_mps > 0 else 0.0
        return min(self.aim_ahead_ms / 1000.0 + flight, 0.5)


def default_path():
    return Path(os.environ.get("APPDATA", Path.home())) / "Mosquito_Turret_ARMOR" / "settings.json"


def load(path=None):
    settings = Settings()
    try:
        saved = json.loads(Path(path or default_path()).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return settings
    for field in fields(Settings):
        try:
            settings.set(field.name, saved[field.name])
        except (KeyError, TypeError, ValueError):
            pass  # keep the default for a missing or bad value
    return settings


def save(settings, path=None):
    path = Path(path or default_path())
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(asdict(settings), indent=2), encoding="utf-8")
