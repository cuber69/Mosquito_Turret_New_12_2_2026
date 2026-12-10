import os
import unittest

import numpy as np

from turret.config import (ABORT_CLASSES, ENGAGE_CLASSES, CameraConfig, DetectConfig,
                           InterlockConfig)
from turret.geometry import aim_angles, camera_to_world
from turret.interlock import Detection, SafetyInterlock
from turret.kalman import KalmanFilter3D
from turret.link import LinkError, SimTransport, Status, TurretLink
from turret.pipeline import Tracker
from turret.synthetic import render
from turret.vision import BackgroundSubtractor, triangulate

CAM, DET = CameraConfig(), DetectConfig()


class VisionTests(unittest.TestCase):
    def detect(self, point):
        subs = [BackgroundSubtractor(DET), BackgroundSubtractor(DET)]
        for _ in range(DET.warmup_frames):
            for s, img in zip(subs, render(None, CAM)):
                s.detect(img)
        return [s.detect(img) for s, img in zip(subs, render(point, CAM))]

    def test_depth_matches_truth(self):
        truth = np.array([0.15, -0.05, 1.5])
        points = triangulate(*self.detect(truth), CAM, DET)
        self.assertEqual(len(points), 1)
        np.testing.assert_allclose(points[0], truth, atol=0.02)

    def test_empty_scene(self):
        self.assertEqual(self.detect(None), [[], []])

    def test_ambiguous_match_dropped(self):
        self.assertEqual(triangulate([(700, 400, 9)], [(500, 400, 9), (550, 400, 9)], CAM, DET), [])

    def test_geometry(self):
        for pan in (30, 90, 150):
            p, t, r = aim_angles(camera_to_world((0, 0, 2.0), pan))
            self.assertAlmostEqual(p, pan)
            self.assertAlmostEqual(t, 0)
            self.assertAlmostEqual(r, 2)
        self.assertGreater(aim_angles(camera_to_world((0, -1, 2), 90))[1], 0)

    def test_pitched_camera_round_trip(self):
        from turret.demo_world import world_to_camera
        world = np.array([0.3, 0.2, 1.4])
        for pan in (-54, 90, 200):
            back = camera_to_world(world_to_camera(world, pan, 15), pan, 15)
            np.testing.assert_allclose(back, world, atol=1e-9)

    def test_bad_calibration_falls_back_safely(self):
        from dataclasses import replace
        wrong = replace(CAM, focal_px=CAM.focal_px * 1.1, pitch_deg=CAM.pitch_deg + 3)
        tracker = Tracker(wrong, DET)
        for _ in range(DET.warmup_frames + 5):
            tracker.process(*self.scene(90), Status("AIM", 90, 0, True), 0.033)
        for i in range(1, 31):  # the shift is wrong, so it must relearn, not see targets
            pan = 90 + i
            self.assertIsNone(tracker.process(*self.scene(pan), Status("AIM", pan, 0, True), 0.033))

    def test_kalman_learns_velocity(self):
        rng = np.random.default_rng(1)
        kf = KalmanFilter3D([0, 0, 2])
        for i in range(1, 201):
            kf.predict(0.02)
            kf.update([0.5 * i * 0.02, 0, 2] + rng.normal(0, 0.01, 3))
        self.assertAlmostEqual(kf.x[3], 0.5, delta=0.15)

    def test_tracker_ignores_frames_during_big_jumps(self):
        tracker = Tracker(CAM, DET)
        for i in range(40):
            status = Status("SEARCH", 30 + 10 * i, 0, False)
            self.assertIsNone(tracker.process(*render((0, 0, 1.5), CAM), status, 0.02))

    def scene(self, pan, world=None):
        """Stereo frames of a textured 360 degree room at this pan, with an optional target."""
        import cv2
        from turret.demo_world import world_to_camera
        if not hasattr(self, "room"):  # 8 pixels per degree of azimuth and elevation
            rng = np.random.default_rng(2)
            noise = cv2.GaussianBlur(rng.normal(0, 1, (1440, 2880)), (0, 0), 5)
            self.room = np.clip(100 + 500 * noise, 0, 255).astype(np.float32)
            u, v = np.meshgrid(np.arange(CAM.width), np.arange(CAM.height))
            self.rays = np.stack([(u - CAM.cx) / CAM.focal_px, (v - CAM.cy) / CAM.focal_px,
                                  np.ones(u.shape)], -1)
        rotation = np.column_stack([camera_to_world(e, pan, CAM.pitch_deg) for e in np.eye(3)])
        x, y, z = np.moveaxis(self.rays @ rotation.T, -1, 0)
        azimuth = (np.degrees(np.arctan2(x, z)) + 180) * 8  # seam behind the turret
        elevation = (90 - np.degrees(np.arctan2(y, np.hypot(x, z)))) * 8
        room = cv2.remap(self.room, azimuth.astype(np.float32), elevation.astype(np.float32),
                         cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT)
        point = None if world is None else world_to_camera(world, pan, CAM.pitch_deg)
        return [np.where(dot != 40, dot, room).astype(np.uint8)
                for dot in render(point, CAM)]

    def test_panning_keeps_background(self):
        tracker = Tracker(CAM, DET)
        for _ in range(DET.warmup_frames + 5):
            tracker.process(*self.scene(90), Status("AIM", 90, 0, True), 0.033)
        for i in range(1, 31):  # pan at 3 deg a frame: no false targets
            pan = 90 + 3 * i
            self.assertIsNone(tracker.process(*self.scene(pan), Status("AIM", pan, 0, True), 0.033))
            self.assertEqual(tracker.left.detect(self.scene(pan)[0]), [], f"pan {pan}")
        world = camera_to_world((0.1, 0, 1.5), 180, CAM.pitch_deg)
        found = [tracker.process(*self.scene(180 + 3 * i, world),
                                 Status("AIM", 180 + 3 * i, 0, True), 0.033) for i in range(1, 6)]
        self.assertIsNotNone(found[-1])  # seen while still panning
        self.assertAlmostEqual(found[-1][2], 1.5, delta=0.15)


class InterlockTests(unittest.TestCase):
    def setUp(self):
        self.lock = SafetyInterlock(ENGAGE_CLASSES | ABORT_CLASSES)
        self.good = [Detection("mosquito", 0.95, True)]
        self.now = 100.0

    def run_frame(self, detections, **over):
        self.now += 0.02
        args = dict(now=self.now, frame_time=self.now, armed=True,
                    aim_error_deg=0.2, range_m=1.5)
        args.update(over)
        return self.lock.evaluate(detections, **args)

    def confirm(self):
        for _ in range(InterlockConfig().consecutive_frames):
            result = self.run_frame(self.good)
        return result

    def test_needs_consecutive_frames(self):
        for _ in range(4):
            self.assertFalse(self.run_frame(self.good)[0])
        self.assertTrue(self.run_frame(self.good)[0])
        self.assertFalse(self.run_frame([])[0])
        self.assertFalse(self.run_frame(self.good)[0])

    def test_every_abort_class_blocks_and_latches(self):
        for label in ABORT_CLASSES:
            self.setUp()
            self.confirm()
            bad = self.good + [Detection(label, 0.3)]
            self.assertEqual(self.run_frame(bad), (False, "hard abort"))
            self.assertEqual(self.run_frame(self.good), (False, "hard abort"))

    def test_fails_closed(self):
        nan = float("nan")
        cases = [dict(armed=False), dict(armed=1), dict(aim_error_deg=nan),
                 dict(aim_error_deg=5), dict(range_m=nan), dict(range_m=10),
                 dict(frame_time=0), dict(frame_time=nan)]
        for over in cases:
            self.confirm()
            self.assertFalse(self.run_frame(self.good, **over)[0], over)
        for dets in (None, [], [Detection("mosquito", 0.5, True)],
                     [Detection("moth", 0.99, True)], [Detection("mosquito", nan, True)],
                     [Detection("mosquito", 0.99, False)]):
            self.confirm()
            self.assertFalse(self.run_frame(dets)[0], dets)

    def test_rejects_incomplete_model(self):
        with self.assertRaises(ValueError):
            SafetyInterlock(ENGAGE_CLASSES)


SIM = os.environ.get("TURRET_SIM")


@unittest.skipUnless(SIM, "set TURRET_SIM to the simulator executable")
class SimLinkTests(unittest.TestCase):
    def setUp(self):
        self.sim = SimTransport(SIM)
        self.link = TurretLink(self.sim)
        self.addCleanup(self.sim.close)

    def test_aim_clamps_and_settles(self):
        self.link.aim(120, 99)
        for _ in range(100):
            self.sim.tick(20)
            self.link.ping()
        self.assertEqual(self.link.status(), Status("AIM", 120.0, 60.0, True))

    def test_link_loss_stops(self):
        self.link.search()
        self.sim.tick(2000)
        self.assertEqual(self.link.status().mode, "IDLE")

    def test_bad_command_raises(self):
        with self.assertRaises(LinkError):
            self.link.aim(float("nan"), 0)

    def test_demo_target_is_tracked(self):
        from turret.controller import Controller
        from turret.demo_world import DemoWorld
        for stand in (False, True):
            self.link.mode(stand)
            controller, world = Controller(self.link), DemoWorld(CAM)
            controller.search()
            errors = []
            for _ in range(900):
                self.sim.tick(33)
                left, right, _ = world.frames(self.link.status(), 0.033)
                controller.step(left, right, 0.033)
                if controller.target:
                    errors.append(abs(controller.target[2] - 1.5))
            self.assertGreater(len(errors), 100, f"stand={stand}")
            self.assertLess(np.median(errors), 0.15)

    def test_demo_keeps_target_centred(self):
        from turret.controller import Controller
        from turret.demo_world import DemoWorld
        self.link.mode(True)
        controller, world = Controller(self.link), DemoWorld(CAM)
        controller.search()
        errors = []
        for i in range(900):
            self.sim.tick(33)
            status = self.link.status()
            left, right, _ = world.frames(status, 0.033)
            controller.step(left, right, 0.033)
            if i > 300 and world.t % 14 < 12:  # settled, target visible
                t = world.t
                pan = aim_angles([0.35 * np.sin(t * 1.3), 0.12 + 0.08 * np.sin(t * 2.1), 1.5])[0]
                errors.append(abs(pan - status.pan))
        self.assertLess(np.median(errors), 3.0)

    def test_webcam_mode_follows_object(self):
        from turret.webcam import WebcamTracker
        tracker = WebcamTracker(self.link)
        tracker.search()
        frame = np.full((480, 640), 40, np.uint8)
        for _ in range(20):
            tracker.step(frame)
        moved = frame.copy()
        moved[100:140, 500:540] = 220  # up and to the right
        for _ in range(10):
            tracker.step(moved)
            self.sim.tick(33)
        status = self.link.status()
        self.assertGreater(status.pan, 90)
        self.assertGreater(status.tilt, 0)

class WebcamTests(unittest.TestCase):
    class FakeLink:
        def __init__(self): self.aims = []
        def status(self): return Status("AIM", 90.0, 0.0, True)
        def stop(self): pass
        def aim(self, pan, tilt): self.aims.append((pan, tilt))

    def test_sticks_to_target_and_holds_through_gaps(self):
        from turret.webcam import WebcamTracker
        tracker = WebcamTracker(self.FakeLink())
        tracker.search()
        empty = np.full((480, 640), 40, np.uint8)
        for _ in range(20):
            tracker.step(empty)
        hand = empty.copy()
        hand[200:260, 100:160] = 220
        for _ in range(3):
            tracker.step(hand)
        first = tracker.link.aims[-1]
        self.assertLess(first[0], 90)  # left of centre
        both = hand.copy()
        both[100:300, 400:600] = 220  # something bigger appears elsewhere
        tracker.step(both)
        self.assertLess(tracker.pixel[0], 320)  # still on the first one
        tracker.subtractor.reset()  # nothing detected for a few frames
        for _ in range(3):
            tracker.step(empty)
        self.assertEqual(tracker.link.aims[-1], tracker.link.aims[-4])  # aim held
        self.assertIsNotNone(tracker.pixel)


class DetectorTests(unittest.TestCase):
    def test_mosquito_model_sees_full_resolution_crop(self):
        from types import SimpleNamespace
        from turret.detector import MosquitoDetector
        seen = {}

        class FakeModel:
            def __init__(self, name): self.name = name
            def predict(self, image, **_):
                seen[self.name] = image.shape
                box = SimpleNamespace(xyxy=[SimpleNamespace(tolist=lambda: [10, 20, 30, 40])],
                                      conf=[0.9])
                return [SimpleNamespace(boxes=[box])]

        detector = MosquitoDetector.__new__(MosquitoDetector)
        detector.mosquito, detector.person = FakeModel("mosquito"), FakeModel("person")
        detector.mosquito_ids, detector.confidence, detector.person_confidence = [0], 0.5, 0.35
        frame = np.zeros((720, 1280, 3), np.uint8)
        found = dict((f[5], f[:4]) for f in detector.detect(frame, focus=(1000, 100)))
        self.assertEqual(seen, {"mosquito": (320, 320, 3), "person": (720, 1280, 3)})
        self.assertEqual(found["mosquito"], (850, 20, 870, 40))  # crop starts at (840, 0)
        self.assertEqual(found["person"], (10, 20, 30, 40))


class SettingsTests(unittest.TestCase):
    def test_limits_and_lead(self):
        from turret.settings import Settings
        s = Settings()
        for bad in ("abc", "nan", "-1", "9999", ""):
            with self.assertRaises(ValueError):
                s.set("aim_ahead_ms", bad)
        self.assertAlmostEqual(s.lead_s(2.0), 0.05)
        s.set("salt_speed_mps", 20)
        self.assertAlmostEqual(s.lead_s(2.0), 0.15)
        s.set("pressure_psi", 80)
        self.assertAlmostEqual(s.lead_s(2.0), 0.15)  # pressure is only a note

    def test_save_and_load(self):
        import tempfile
        from pathlib import Path
        from turret.settings import Settings, load, save
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "s.json"
            self.assertEqual(load(path), Settings())
            save(Settings(aim_ahead_ms=120), path)
            self.assertEqual(load(path).aim_ahead_ms, 120)
            path.write_text('{"aim_ahead_ms": "junk", "max_distance_m": 2}')
            self.assertEqual(load(path), Settings(max_distance_m=2))

    def test_aims_ahead_of_moving_target(self):
        from turret.controller import Controller
        from turret.settings import Settings

        class FakeLink:
            def status(self): return Status("SEARCH", 90.0, 0.0, True)
            def stop(self): pass
            def search(self): pass
            def aim(self, pan, tilt): pass

        controller = Controller(FakeLink(), settings=Settings(aim_ahead_ms=200))
        controller.search()
        blank = render(None, CAM)
        for _ in range(40):
            controller.step(*blank, 0.033)
        for i in range(30):
            x = -0.5 + 0.5 * 0.033 * i  # 0.5 m/s to the right
            controller.step(*render((x, 0, 1.5), CAM), 0.033)
        ahead = controller.aim_point[0] - controller.tracker.kf.x[0]
        self.assertAlmostEqual(ahead, 0.1, delta=0.04)

class CaptureTests(unittest.TestCase):
    def test_rate_limit_and_log(self):
        import tempfile
        from turret.capture import Collector
        now = [0.0]
        image = np.zeros((20, 30, 3), np.uint8)
        with tempfile.TemporaryDirectory() as tmp:
            c = Collector(tmp, clock=lambda: now[0])
            self.assertTrue(c.save(image, "webcam").exists())
            now[0] = 0.5
            self.assertIsNone(c.save(image, "webcam"))
            self.assertIsNotNone(c.save(image, "webcam", force=True))
            now[0] = 2.0
            self.assertIsNotNone(c.save(image, "webcam"))
            self.assertEqual(len((c.folder / "captures.csv").read_text().splitlines()), 4)

    def test_crop_stays_inside(self):
        from turret.capture import crop_around
        image = np.zeros((480, 640, 3), np.uint8)
        for point in ((0, 0), (639, 479), (320, 240)):
            self.assertEqual(crop_around(image, point).shape, (320, 320, 3))

class AppTests(unittest.TestCase):
    def test_app_loads(self):
        import importlib
        importlib.import_module("app")


if __name__ == "__main__":
    unittest.main()
