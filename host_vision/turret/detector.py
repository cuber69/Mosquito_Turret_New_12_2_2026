"""Runs the models on a frame. Display only: it controls nothing.

People come from the standard pre-trained YOLOv8n, mosquitoes from our own model.
Needs ultralytics and PyTorch, so it works from Python but not in the .exe.
"""
from pathlib import Path

from .capture import crop_box

MODELS = Path(__file__).resolve().parents[2] / "models"
MOSQUITO_MODEL = MODELS / "practice_partial.pt"
PERSON_MODEL = MODELS / "yolov8n.pt"  # COCO; its class 0 is "person"


class MosquitoDetector:
    def __init__(self, confidence=0.5, person_confidence=0.35):
        for path in (MOSQUITO_MODEL, PERSON_MODEL):
            if not path.is_file():
                raise FileNotFoundError(f"no model at {path}")
        from ultralytics import YOLO
        self.mosquito, self.person = YOLO(str(MOSQUITO_MODEL)), YOLO(str(PERSON_MODEL))
        self.confidence, self.person_confidence = confidence, person_confidence
        self.mosquito_ids = [i for i, name in self.mosquito.names.items() if name == "mosquito"]

    def detect(self, bgr, focus=None):
        """Return [(x1, y1, x2, y2, confidence, class name)] in image pixels.

        People are looked for in the whole picture. Mosquitoes are looked for in a
        full-resolution 320 pixel square around focus (the tracked target), like the
        sniper camera and like the training captures; the whole picture shrunk to
        320 pixels makes a mosquito too small to see. Without focus, the whole picture.
        """
        left = top = 0
        area = bgr
        if focus is not None:
            left, top, side = crop_box(bgr, focus)
            area = bgr[top:top + side, left:left + side]
        found = []
        for model, name, classes, conf, image, (dx, dy) in (
                (self.mosquito, "mosquito", self.mosquito_ids, self.confidence, area, (left, top)),
                (self.person, "person", [0], self.person_confidence, bgr, (0, 0))):
            boxes = model.predict(image, imgsz=320, classes=classes, conf=conf,
                                  verbose=False)[0].boxes
            for b in boxes:
                x1, y1, x2, y2 = b.xyxy[0].tolist()
                found.append((x1 + dx, y1 + dy, x2 + dx, y2 + dy, float(b.conf[0]), name))
        return found
