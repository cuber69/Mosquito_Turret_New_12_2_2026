"""Mosquito_Turret_ARMOR: camera views, tracking and motor control."""
import sys
import threading
import time
import tkinter as tk
from pathlib import Path
from tkinter import messagebox, ttk

import cv2
from PIL import Image, ImageTk
from serial.tools import list_ports

from turret import settings as settings_file
from turret.capture import Collector, crop_around, crop_box
from turret.config import CameraConfig
from turret.controller import Controller
from turret.demo_world import DemoWorld
from turret.link import SerialTransport, SimTransport, TurretLink
from turret.webcam import WebcamTracker

NAME = "Mosquito_Turret_ARMOR"
VIEW = (384, 216)


def sim_path():
    if getattr(sys, "frozen", False):
        return Path(sys._MEIPASS) / "sim.exe"
    return Path.home() / "AppData/Local/Temp/turret_build/sim.exe"


class App:
    def __init__(self, root):
        self.root = root
        self.transport = self.controller = self.world = None
        self.cameras = []
        self.webcam = False
        self.settings = settings_file.load()
        self.collector = Collector()
        self.latest = None  # (image, source) for the Save now button
        self.detector = None
        # Detection runs in its own thread so the video and tracking stay smooth.
        self.detect_input, self.found, self.detect_error = None, [], None
        self.last = time.monotonic()
        root.title(NAME)
        root.protocol("WM_DELETE_WINDOW", self.close)

        top = ttk.Frame(root, padding=6)
        top.pack(fill="x")
        self.mode = tk.StringVar(value="sim")
        ttk.Label(top, text="Mode:").pack(side="left")
        for value, label in (("sim", "Simulator"),
                             ("webcam", "Webcam test (simulated motors)"),
                             ("hardware", "Real cameras + motors")):
            ttk.Radiobutton(top, text=label, value=value, variable=self.mode,
                            command=self.mode_changed).pack(side="left", padx=6)
        ttk.Button(top, text="Connect", command=self.connect).pack(side="left", padx=12)
        ttk.Button(top, text="Disconnect", command=self.disconnect).pack(side="left")

        row = ttk.Frame(root, padding=6)
        row.pack(fill="x")
        self.indices, self.camera_boxes = [], []
        for i, label in enumerate(("Left eye", "Right eye", "Sniper")):
            var = tk.StringVar(value=str(i))
            ttk.Label(row, text=f"  {label}: camera").pack(side="left")
            box = ttk.Combobox(row, textvariable=var, width=3, values=[str(n) for n in range(6)],
                               state="readonly")
            box.pack(side="left")
            self.indices.append(var)
            self.camera_boxes.append(box)
        ttk.Button(row, text="Find cameras...",
                   command=self.find_cameras).pack(side="left", padx=8)
        ttk.Label(row, text="ESP32 port").pack(side="left")
        self.port = tk.StringVar()
        self.port_box = ttk.Combobox(row, textvariable=self.port, width=9,
                                     postcommand=self.refresh_ports)
        self.port_box.pack(side="left", padx=4)
        self.stand = tk.BooleanVar(value=True)
        self.stand_box = ttk.Checkbutton(row, text="Stand mode", variable=self.stand)
        self.stand_box.pack(side="left", padx=8)
        self.refresh_ports()
        self.mode_changed()

        tune = ttk.Frame(root, padding=6)
        tune.pack(fill="x")
        self.fields = {}
        for name, (label, _low, _high) in settings_file.LIMITS.items():
            ttk.Label(tune, text=f"  {label}").pack(side="left")
            var = tk.StringVar(value=f"{getattr(self.settings, name):g}")
            entry = ttk.Entry(tune, textvariable=var, width=6)
            entry.pack(side="left", padx=3)
            entry.bind("<Return>", lambda e: self.apply_settings())
            self.fields[name] = var
        ttk.Button(tune, text="Apply & save",
                   command=self.apply_settings).pack(side="left", padx=8)

        capture = ttk.Frame(root, padding=6)
        capture.pack(fill="x")
        self.collect = tk.BooleanVar(value=False)  # off: people may be in view
        ttk.Checkbutton(capture, text="Collect images when something moves (max 1 per second)",
                        variable=self.collect).pack(side="left")
        ttk.Button(capture, text="Save now", command=self.save_now).pack(side="left", padx=8)
        self.detect = tk.BooleanVar(value=False)
        frozen = getattr(sys, "frozen", False)  # the .exe has no AI libraries
        ttk.Checkbutton(capture, variable=self.detect, command=self.load_detector,
                        state="disabled" if frozen else "normal",
                        text="Detect: use Run_ARMOR_with_detection.bat" if frozen
                        else "Detect mosquito + person (webcam test)").pack(side="left", padx=8)
        self.capture_text = tk.StringVar(value=f"Saves to {self.collector.folder}")
        ttk.Label(capture, textvariable=self.capture_text).pack(side="left")

        views = ttk.Frame(root)
        views.pack()
        self.views = []
        for i, name in enumerate(("Left eye", "Right eye", "Sniper")):
            ttk.Label(views, text=name).grid(row=0, column=i)
            canvas = tk.Canvas(views, width=VIEW[0], height=VIEW[1], bg="black")
            canvas.grid(row=1, column=i, padx=3)
            self.views.append(canvas)

        bar = ttk.Frame(root, padding=6)
        bar.pack(fill="x")
        tk.Button(bar, text="STOP", bg="#c00", fg="white", font=("Segoe UI", 16, "bold"),
                  width=8, command=lambda: self.act("stop")).pack(side="left")
        ttk.Button(bar, text="Search & track",
                   command=lambda: self.act("search")).pack(side="left", padx=8)
        self.pan = tk.DoubleVar(value=90)
        self.tilt = tk.DoubleVar(value=0)
        for label, var, lo, hi in (("Pan", self.pan, -90, 270), ("Tilt", self.tilt, -15, 60)):
            tk.Scale(bar, label=label, variable=var, from_=lo, to=hi, orient="horizontal",
                     length=260).pack(side="left", padx=4)
        ttk.Button(bar, text="Move",
                   command=lambda: self.act("manual", self.pan.get(), self.tilt.get())
                   ).pack(side="left")
        self.status = tk.StringVar(value="Not connected. Choose a mode and press Connect.")
        ttk.Label(root, textvariable=self.status, padding=6).pack(fill="x")
        root.bind("<Escape>", lambda e: self.act("stop"))
        root.bind("<space>", lambda e: self.act("stop"))
        for key in ("<q>", "<Q>"):
            root.bind(key, self.quit_key)
        self.tick()

    def refresh_ports(self):
        ports = [p.device for p in list_ports.comports()]
        self.port_box["values"] = ports
        if ports and not self.port.get():
            self.port.set(ports[-1])

    def mode_changed(self):
        if self.transport:
            self.disconnect()
        mode = self.mode.get()
        # The current firmware has no stand-mode pan driver.
        self.stand.set(mode == "sim")
        self.stand_box.state(["!disabled" if mode == "sim" else "disabled"])
        for i, box in enumerate(self.camera_boxes):
            used = mode == "hardware" or (mode == "webcam" and i == 0)
            box.state(["!disabled" if used else "disabled"])
        self.port_box.state(["!disabled" if mode == "hardware" else "disabled"])

    def find_cameras(self):
        """Show one snapshot per camera and let the user give each a role."""
        self.disconnect()
        window = tk.Toplevel(self.root)
        window.title("Which camera is which?")
        window.transient(self.root)
        self.root.config(cursor="watch")
        self.root.update()
        found = 0
        for index in range(6):
            cam = cv2.VideoCapture(index, cv2.CAP_DSHOW)
            ok = False
            for _ in range(5):  # first frames are often dark
                ok, frame = cam.read() if cam.isOpened() else (False, None)
            cam.release()
            if not ok:
                continue
            cell = ttk.Frame(window, padding=6)
            cell.grid(row=found // 3, column=found % 3)
            photo = ImageTk.PhotoImage(
                Image.fromarray(cv2.cvtColor(cv2.resize(frame, (288, 162)), cv2.COLOR_BGR2RGB)))
            label = ttk.Label(cell, image=photo, text=f"Camera {index}", compound="top")
            label.image = photo
            label.pack()
            for var, role in zip(self.indices, ("Left eye / webcam", "Right eye", "Sniper")):
                ttk.Button(cell, text=f"Use as {role}",
                           command=lambda v=var, n=index: v.set(str(n))).pack(fill="x")
            found += 1
        self.root.config(cursor="")
        if not found:
            ttk.Label(window, padding=20,
                      text="No cameras found. Check the cable and Windows camera access.").grid()

    def connect(self):
        self.disconnect()
        mode = self.mode.get()
        webcam, demo = mode == "webcam", mode == "sim"
        if mode == "hardware":
            if len({v.get() for v in self.indices}) != 3:
                messagebox.showerror(NAME, "Choose a different camera for each of the three roles.")
                return
            if not self.port.get():
                messagebox.showerror(NAME, "Choose the ESP32 port.")
                return
            if not messagebox.askokcancel(
                    NAME, "The motors will move. Keep clear of the turret and keep the "
                          "power switch within reach. Continue?"):
                return
        try:
            if webcam:  # uses the "Left eye" camera; the turret is simulated
                cam = cv2.VideoCapture(int(self.indices[0].get()), cv2.CAP_DSHOW)
                self.cameras.append(cam)
                if not cam.isOpened():
                    raise RuntimeError("webcam did not open; pick another Left eye camera")
                self.transport = SimTransport(sim_path())
                self.webcam = True
            elif demo:
                self.transport = SimTransport(sim_path())
                self.world = DemoWorld(CameraConfig())
            else:
                for var in self.indices:
                    cam = cv2.VideoCapture(int(var.get()), cv2.CAP_DSHOW)
                    self.cameras.append(cam)
                    cam.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
                    cam.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
                    if not cam.isOpened():
                        raise RuntimeError(f"camera #{var.get()} did not open")
                self.transport = SerialTransport(self.port.get())
                time.sleep(2.0)  # the ESP32 may reboot when the port opens
            link = TurretLink(self.transport)
            link.mode(self.stand.get() and not webcam)
            self.controller = (WebcamTracker(link) if webcam
                               else Controller(link, settings=self.settings))
            self.last = time.monotonic()
        except Exception as error:
            self.disconnect()
            messagebox.showerror(NAME, f"Could not connect: {error}")

    def load_detector(self):
        if not self.detect.get() or self.detector:
            return
        self.root.config(cursor="watch")
        self.root.update()
        try:
            from turret.detector import MosquitoDetector
            self.detector = MosquitoDetector()
            threading.Thread(target=self.detect_loop, daemon=True).start()
        except Exception as error:
            self.detect.set(False)
            messagebox.showerror(NAME, "Could not load the model. Detection works when the "
                                       f"app is run with Python, not from the .exe.\n\n{error}")
        finally:
            self.root.config(cursor="")

    def detect_loop(self):
        """Run the models on the newest webcam frame, one at a time."""
        while True:
            job, self.detect_input = self.detect_input, None
            if job is None:
                time.sleep(0.005)
                continue
            try:
                self.found = self.detector.detect(*job)
            except Exception as error:  # shown by the window, not raised here
                self.found, self.detect_error = [], error

    def save_image(self, force=False):
        if self.latest is None:
            return
        try:
            if self.collector.save(*self.latest, force=force):
                self.capture_text.set(f"Saved {self.collector.count} to {self.collector.folder}")
        except OSError as error:
            self.collect.set(False)
            self.capture_text.set(f"Could not save: {error}")

    def save_now(self):
        self.save_image(force=True)

    def apply_settings(self):
        updated = settings_file.Settings()
        try:
            for name, var in self.fields.items():
                updated.set(name, var.get())
        except ValueError as error:
            messagebox.showerror(NAME, f"Nothing changed. {error}")
            return
        vars(self.settings).update(vars(updated))
        if isinstance(self.controller, Controller):
            self.controller.apply_settings()
        try:
            settings_file.save(self.settings)
        except OSError as error:
            messagebox.showerror(NAME, f"Applied, but could not save: {error}")

    def disconnect(self):
        if self.controller:
            try:
                self.controller.stop()
            except Exception:
                pass  # the firmware also stops by itself when the link goes quiet
        for cam in self.cameras:
            cam.release()
        if self.transport:
            try:
                self.transport.close()
            except Exception:
                pass
        self.transport = self.controller = self.world = None
        self.cameras = []
        self.webcam = False
        self.latest = None
        self.status.set("Not connected.")

    def act(self, name, *args):
        if self.controller:
            try:
                getattr(self.controller, name)(*args)
            except Exception as error:
                self.fail(error)

    def fail(self, error):
        self.disconnect()
        self.status.set(f"Disconnected after an error: {error}")

    def read_camera(self, cam, gray=True):
        ok, frame = cam.read()
        if not ok:
            raise RuntimeError("a camera stopped sending frames")
        return cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if gray else frame

    def tick(self):
        if self.controller:
            try:
                self.update_once()
            except Exception as error:
                self.fail(error)
        self.root.after(15, self.tick)

    def update_once(self):
        now = time.monotonic()
        dt, self.last = min(now - self.last, 0.2), now
        c = self.controller
        if self.webcam:
            self.update_webcam(dt)
            return
        if self.world:
            self.transport.tick(dt * 1000)
            left, right, tele = self.world.frames(c.link.status(), dt)
        else:
            left, right = (self.read_camera(cam) for cam in self.cameras[:2])
            colour = self.read_camera(self.cameras[2], gray=False)  # sniper
            tele = cv2.cvtColor(colour, cv2.COLOR_BGR2GRAY)
        if left.shape != (c.cam.height, c.cam.width) or right.shape != left.shape:
            raise RuntimeError(f"eye cameras must give {c.cam.width}x{c.cam.height}")
        s = c.step(left, right, dt)
        # Save the whole sniper image: the target may not be at its centre.
        self.latest = (tele, "simulator") if self.world else (colour, "sniper")
        if self.collect.get() and c.target:
            self.save_image()
        for i, (canvas, frame) in enumerate(zip(self.views, (left, right, tele if self.world else colour))):
            canvas.image = self.photo(frame)
            canvas.delete("all")
            canvas.create_image(0, 0, anchor="nw", image=canvas.image)
            if i == 0 and c.target and c.tracker.kf:
                x, y, z = c.tracker.kf.x[:3]
                self.mark(canvas, (x, y, z), s.pan, c.cam)
                if c.aim_point is not None:  # yellow: where it is expected to be
                    self.mark(canvas, c.aim_point, s.pan, c.cam, "#ff0", 4)
            if i == 2:
                canvas.create_line(182, 108, 202, 108, fill="#0f0")
                canvas.create_line(192, 98, 192, 118, fill="#0f0")
        text = f"{'DEMO' if self.world else 'HARDWARE (uncalibrated: distances unreliable)'}" \
               f"  |  {c.state}  |  pan {s.pan:.1f}  tilt {s.tilt:.1f}"
        if c.target:
            text += f"  |  target pan {c.target[0]:.1f} tilt {c.target[1]:.1f} " \
                    f"range {c.target[2]:.2f} m"
        self.status.set(text)

    def photo(self, image):
        """Grayscale or OpenCV BGR image -> picture for a view."""
        image = cv2.resize(image, VIEW)
        if image.ndim == 3:
            image = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
        return ImageTk.PhotoImage(Image.fromarray(image))

    def update_webcam(self, dt):
        c = self.controller
        self.transport.tick(dt * 1000)
        colour = cv2.flip(self.read_camera(self.cameras[0], gray=False), 1)  # mirror view
        frame = cv2.cvtColor(colour, cv2.COLOR_BGR2GRAY)
        s = c.step(frame, dt)
        crop = crop_around(colour, c.pixel) if c.pixel else colour
        self.latest = (crop, "webcam")
        if self.collect.get() and c.pixel:
            self.save_image()
        h, w = frame.shape
        if self.detect_error:
            error, self.detect_error = self.detect_error, None
            self.detect.set(False)
            messagebox.showerror(NAME, f"Detection stopped after an error: {error}")
        if self.detect.get() and self.detector:
            self.detect_input = (colour, c.pixel)  # boxes arrive a frame or two later
            found = self.found
        else:
            found = self.found = []
        zoom = colour
        if c.pixel:  # stand-in for the sniper camera: crop around the target
            u = int(min(max(c.pixel[0], w / 8), w * 7 / 8))
            v = int(min(max(c.pixel[1], h / 8), h * 7 / 8))
            zoom = colour[v - h // 8:v + h // 8, u - w // 8:u + w // 8]
        for i, (canvas, image) in enumerate(zip(self.views, (frame, frame, zoom))):
            canvas.image = self.photo(image)
            canvas.delete("all")
            canvas.create_image(0, 0, anchor="nw", image=canvas.image)
            if c.pixel and i < 2:
                u, v = c.pixel[0] * VIEW[0] / w, c.pixel[1] * VIEW[1] / h
                canvas.create_rectangle(u - 12, v - 12, u + 12, v + 12,
                                        outline="#0f0", width=2)
        sx, sy = VIEW[0] / w, VIEW[1] / h
        if self.detect.get() and c.pixel:  # yellow: where the mosquito model looks
            left, top, side = crop_box(colour, c.pixel)
            self.views[0].create_rectangle(left * sx, top * sy, (left + side) * sx,
                                           (top + side) * sy, outline="#ff0", dash=(4, 4))
        for x1, y1, x2, y2, score, label in found:
            self.views[0].create_rectangle(x1 * sx, y1 * sy, x2 * sx, y2 * sy,
                                           outline="#f00", width=2)
            self.views[0].create_text(x1 * sx, y1 * sy - 8, anchor="w", fill="#f00",
                                      text=f"{label} {score:.0%}")
        self.status.set(f"WEBCAM TEST (no distance, simulated motors)  |  {c.state}  |  "
                        f"pan {s.pan:.1f}  tilt {s.tilt:.1f}")

    def mark(self, canvas, world, pan, cam, colour="#0f0", size=9):
        from turret.demo_world import world_to_camera
        x, y, z = world_to_camera(world, pan, cam.pitch_deg)
        if z > 0:
            u = (cam.cx + cam.focal_px * x / z) * VIEW[0] / cam.width
            v = (cam.cy + cam.focal_px * y / z) * VIEW[1] / cam.height
            canvas.create_rectangle(u - size, v - size, u + size, v + size,
                                    outline=colour, width=2)

    def quit_key(self, event):
        if not isinstance(event.widget, (tk.Entry, ttk.Entry)):  # not while typing
            self.close()

    def close(self):
        self.disconnect()
        self.root.destroy()


def selftest():
    """Run the demo without a window; exit 0 if a target is tracked."""
    transport = SimTransport(sim_path())
    link = TurretLink(transport)
    link.mode(True)
    controller, world = Controller(link), DemoWorld(CameraConfig())
    controller.search()
    tracked = 0
    for _ in range(900):
        transport.tick(33)
        left, right, _tele = world.frames(link.status(), 0.033)
        controller.step(left, right, 0.033)
        tracked += controller.target is not None
    transport.close()
    print("frames with a tracked target:", tracked)
    return 0 if tracked > 30 else 1


if __name__ == "__main__":
    if "--selftest" in sys.argv:
        sys.exit(selftest())
    root = tk.Tk()
    App(root)
    root.mainloop()
