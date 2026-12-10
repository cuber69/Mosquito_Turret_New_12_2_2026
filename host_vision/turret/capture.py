"""Save camera images for labeling. At most one automatic image per second."""
import csv
import sys
import time
from datetime import datetime
from pathlib import Path

import cv2


def default_folder():
    if getattr(sys, "frozen", False):
        base = Path(sys.executable).parent
    else:
        base = Path(__file__).resolve().parents[2]
    return base / "datasets" / "captures"


def crop_box(image, point, size=320):
    """(left, top, side) of a square centred on (u, v), kept inside the image."""
    height, width = image.shape[:2]
    side = min(size, width, height)
    left = int(min(max(point[0] - side / 2, 0), width - side))
    top = int(min(max(point[1] - side / 2, 0), height - side))
    return left, top, side


def crop_around(image, point, size=320):
    """Square crop centred on (u, v), kept inside the image."""
    left, top, side = crop_box(image, point, size)
    return image[top:top + side, left:left + side]


class Collector:
    def __init__(self, folder=None, interval_s=1.0, clock=time.monotonic):
        self.folder = Path(folder or default_folder())
        self.interval_s, self.clock = interval_s, clock
        self.last = None
        self.count = 0

    def save(self, image, source, force=False):
        """Return the saved path, or None if rate limited. Raises OSError on failure."""
        now = self.clock()
        if not force and self.last is not None and now - self.last < self.interval_s:
            return None
        self.folder.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now()
        path = self.folder / f"{source}_{stamp:%Y%m%d_%H%M%S_%f}.png"
        ok, data = cv2.imencode(".png", image)
        if not ok:
            raise OSError("could not encode the image")
        path.write_bytes(data.tobytes())  # handles non-ASCII folder names
        log = self.folder / "captures.csv"
        new = not log.exists()
        with log.open("a", newline="", encoding="utf-8") as handle:
            writer = csv.writer(handle)
            if new:
                writer.writerow(["file", "time", "source", "trigger"])
            writer.writerow([path.name, stamp.isoformat(timespec="seconds"), source,
                             "button" if force else "motion"])
        self.last = now
        self.count += 1
        return path
