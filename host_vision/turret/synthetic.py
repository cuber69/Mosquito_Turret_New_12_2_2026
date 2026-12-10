"""Synthetic rectified stereo frames with a known target position."""
import cv2
import numpy as np


def render(point_cam, cam, radius=4):
    """Return (left, right) images; point_cam=None gives empty background."""
    frames = []
    for offset in (0.0, cam.baseline_m):
        img = np.full((cam.height, cam.width), 40, np.uint8)
        if point_cam is not None:
            x, y, z = point_cam
            u = cam.focal_px * (x - offset) / z + cam.cx
            v = cam.focal_px * y / z + cam.cy
            cv2.circle(img, (round(u * 16), round(v * 16)), radius * 16, 220, -1,
                       cv2.LINE_8, shift=4)
        frames.append(img)
    return frames
