"""Camera <-> turret-base coordinates.

World frame: x right, y up, z forward when pan = 90 degrees.
ASSUMPTIONS to verify on hardware: increasing pan turns right; the left camera,
the pan axis and the barrel pivot coincide (parallax is ignored, and it matters
at close range); the stereo rig pans but does not tilt.
"""
import numpy as np


def camera_to_world(point_cam, pan_deg, pitch_deg=0.0):
    x, y_down, z = point_cam
    y = -y_down
    p = np.radians(pitch_deg)
    y, z = y * np.cos(p) + z * np.sin(p), z * np.cos(p) - y * np.sin(p)
    a = np.radians(pan_deg - 90.0)
    return np.array([x * np.cos(a) + z * np.sin(a), y, z * np.cos(a) - x * np.sin(a)])


def aim_angles(world):
    """Return (pan_deg, tilt_deg, range_m) needed to point at a world point."""
    x, y, z = world
    pan = 90.0 + np.degrees(np.arctan2(x, z))
    tilt = np.degrees(np.arctan2(y, np.hypot(x, z)))
    return float(pan), float(tilt), float(np.linalg.norm(world))


def pan_homography(old_pan_deg, new_pan_deg, cam):
    """3x3 pixel mapping from the old camera view to the new one after a pan move.

    Exact only for a pure rotation: the same assumption as above, that the camera
    sits on the pan axis. Its accuracy depends on the calibrated focal length,
    centre and pitch.
    """
    def rotation(pan):  # camera axes -> world axes
        return np.column_stack([camera_to_world(e, pan, cam.pitch_deg) for e in np.eye(3)])
    K = np.array([[cam.focal_px, 0.0, cam.cx], [0.0, cam.focal_px, cam.cy], [0.0, 0.0, 1.0]])
    return K @ rotation(new_pan_deg).T @ rotation(old_pan_deg) @ np.linalg.inv(K)
