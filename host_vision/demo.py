"""Dry run: synthetic target -> tracker -> real firmware logic in the simulator.

usage: python demo.py PATH_TO_SIM_EXE
"""
import sys

import numpy as np

from turret.config import CameraConfig, DetectConfig
from turret.link import SimTransport, TurretLink
from turret.pipeline import Tracker
from turret.synthetic import render

sim = SimTransport(sys.argv[1])
link = TurretLink(sim)
cam = CameraConfig()
tracker = Tracker(cam, DetectConfig())
sim.tick(500)
for i in range(60):
    target = None if i < 40 else np.array([0.2 + 0.004 * (i - 40), -0.1, 1.5])
    aim = tracker.process(*render(target, cam), link.status(), dt=0.02)
    sim.tick(20)
    link.ping()
    if aim:
        print(f"frame {i}: pan {aim[0]:.1f}  tilt {aim[1]:.1f}  range {aim[2]:.2f} m")
        break
else:
    sys.exit("no target found")
link.aim(aim[0], aim[1])
for _ in range(50):
    sim.tick(20)
    link.ping()
print("turret:", link.status())
sim.close()
