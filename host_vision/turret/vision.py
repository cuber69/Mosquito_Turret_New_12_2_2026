"""Running-average background subtraction and sparse stereo depth."""
import cv2
import numpy as np


class BackgroundSubtractor:
    def __init__(self, cfg):
        self.cfg = cfg
        self.reset()

    def reset(self):
        """Call whenever the camera has moved."""
        self.background = None
        self.frames = 0
        self.changed = 0.0

    def shift(self, homography):
        """Move the learned background to match a camera rotation.

        homography maps pixels of the old view to the new one. Areas that come into
        view have no background yet; they are learned from the next frame.
        """
        if self.background is None:
            return
        h, w = self.background.shape
        self.background = cv2.warpPerspective(
            self.background, homography, (w, h), flags=cv2.INTER_LINEAR,
            borderMode=cv2.BORDER_CONSTANT, borderValue=float("nan"))

    def detect(self, gray):
        """Return [(u, v, area)] for blobs that differ from the background."""
        frame = gray.astype(np.float32)
        if self.background is None:
            self.background = frame.copy()
        unknown = np.isnan(self.background)
        if unknown.any():
            self.background[unknown] = frame[unknown]
        diff = cv2.absdiff(frame, self.background)
        cv2.accumulateWeighted(frame, self.background, self.cfg.learning_rate)
        self.frames += 1
        if self.frames <= self.cfg.warmup_frames:
            return []
        mask = (diff > self.cfg.threshold).astype(np.uint8)
        self.changed = float(mask.mean())  # fraction of the image that changed
        count, _, stats, centroids = cv2.connectedComponentsWithStats(mask)
        return [
            (float(centroids[i][0]), float(centroids[i][1]), int(stats[i, cv2.CC_STAT_AREA]))
            for i in range(1, count)
            if self.cfg.min_area <= stats[i, cv2.CC_STAT_AREA] <= self.cfg.max_area
        ]


def triangulate(left, right, cam, cfg):
    """Match blobs on the same row and return camera-frame (X, Y, Z) points.

    Z = f*B/d.  X right, Y down, Z forward. Ambiguous matches are dropped.
    """
    def candidates(l, r):
        d = l[0] - r[0]
        if d <= 0 or abs(l[1] - r[1]) > cfg.max_row_diff:
            return False
        return cfg.min_depth_m <= cam.focal_px * cam.baseline_m / d <= cfg.max_depth_m

    points = []
    for l in left:
        matches = [r for r in right if candidates(l, r)]
        if len(matches) != 1 or sum(candidates(o, matches[0]) for o in left) != 1:
            continue
        z = cam.focal_px * cam.baseline_m / (l[0] - matches[0][0])
        points.append(np.array([
            (l[0] - cam.cx) * z / cam.focal_px,
            (l[1] - cam.cy) * z / cam.focal_px,
            z,
        ]))
    return points
