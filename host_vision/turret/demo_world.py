"""Synthetic cameras and a moving target for use without hardware."""
import cv2
import numpy as np

from .synthetic import render


def world_to_camera(world, pan_deg, pitch_deg=0.0):
    x, y, z = world
    a = np.radians(pan_deg - 90.0)
    x, z = x * np.cos(a) - z * np.sin(a), x * np.sin(a) + z * np.cos(a)
    p = np.radians(pitch_deg)
    y, z = y * np.cos(p) - z * np.sin(p), z * np.cos(p) + y * np.sin(p)
    return np.array([x, -y, z])


class DemoWorld:
    def __init__(self, cam):
        self.cam = cam
        self.t = 0.0

    def frames(self, status, dt):
        """Return (left, right, telephoto) for the turret's current position."""
        self.t += dt
        world = np.array([0.35 * np.sin(self.t * 1.3), 0.12 + 0.08 * np.sin(self.t * 2.1), 1.5])
        point = world_to_camera(world, status.pan, self.cam.pitch_deg)
        visible = self.t % 14 < 12 and point[2] > 0.2
        left, right = render(point if visible else None, self.cam)
        return left, right, self._telephoto(world_to_camera(world, status.pan) if visible else None,
                                              status.tilt)

    def _telephoto(self, point, tilt):
        img = np.full((360, 480), 40, np.uint8)
        if point is not None:
            x, y, z = point
            az = np.arctan2(x, z)
            el = np.arctan2(-y, np.hypot(x, z)) - np.radians(tilt)
            if abs(az) < 0.5 and abs(el) < 0.5:
                cv2.circle(img, (int(240 + 1500 * np.tan(az)), int(180 - 1500 * np.tan(el))),
                           9, 220, -1)
        return img
