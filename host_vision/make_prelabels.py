"""Draw first-guess boxes on a CVAT export, to correct in CVAT instead of drawing.

usage: python make_prelabels.py EXPORT.zip OUTPUT.zip [--only-unlabelled]

Person boxes come from the standard model and replace your person boxes.
Mosquito boxes come from models/practice_partial.pt, only on pictures where you have
drawn none. The threshold is low on purpose: deleting a wrong box is quicker than
drawing a missed one, and the model's mistakes are the pictures worth labelling.
--only-unlabelled leaves every picture you have drawn boxes on exactly as it is.
Import OUTPUT.zip into the CVAT task (Upload annotations, Ultralytics YOLO Detection).
"""
import sys
import zipfile
from pathlib import Path, PurePosixPath

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
PERSON = "7"
MOSQUITO = "0"
MOSQUITO_CONFIDENCE = 0.2


def find_images(root):
    images = {}
    for path in (root / "datasets").rglob("*"):
        if path.suffix.lower() in {".png", ".jpg", ".jpeg"}:
            images.setdefault(path.stem, path)
    return images


def main(source, target, only_unlabelled=False):
    from ultralytics import YOLO
    model = YOLO(str(ROOT / "models" / "yolov8n.pt"))
    mosquito_model = YOLO(str(ROOT / "models" / "practice_partial.pt"))
    mosquito_ids = [i for i, name in mosquito_model.names.items() if name == "mosquito"]
    images = find_images(ROOT)
    with zipfile.ZipFile(source) as old, zipfile.ZipFile(target, "x") as new:
        for name in ("data.yaml", "train.txt"):
            new.writestr(name, old.read(name))
        existing = {PurePosixPath(n).stem: n for n in old.namelist() if n.startswith("labels/")}
        added = mosquitoes = missing = 0
        for line in old.read("train.txt").decode().splitlines():
            stem = PurePosixPath(line.strip()).stem
            if not stem:
                continue
            kept = old.read(existing[stem]).decode().splitlines() if stem in existing else []
            if only_unlabelled and any(k.strip() for k in kept):
                pass  # yours: copied unchanged
            elif stem not in images:
                missing += 1
            else:
                frame = cv2.imdecode(np.frombuffer(images[stem].read_bytes(), np.uint8), 1)
                boxes = model.predict(frame, imgsz=640, classes=[0], conf=0.35,
                                      verbose=False)[0].boxes
                if len(boxes):  # otherwise keep your own person boxes
                    kept = [k for k in kept if k.split()[:1] != [PERSON]]
                    for x, y, w, h in boxes.xywhn.tolist():
                        kept.append(f"{PERSON} {x:.6f} {y:.6f} {w:.6f} {h:.6f}")
                        added += 1
                if not any(k.split()[:1] == [MOSQUITO] for k in kept):
                    boxes = mosquito_model.predict(frame, imgsz=320, classes=mosquito_ids,
                                                   conf=MOSQUITO_CONFIDENCE,
                                                   verbose=False)[0].boxes
                    for x, y, w, h in boxes.xywhn.tolist():
                        kept.append(f"{MOSQUITO} {x:.6f} {y:.6f} {w:.6f} {h:.6f}")
                        mosquitoes += 1
            if kept:
                new.writestr(existing.get(stem, f"labels/train/{stem}.txt"),
                             "\n".join(kept) + "\n")
    print(f"person boxes drawn: {added} | mosquito boxes drawn: {mosquitoes} | "
          f"pictures not found: {missing}\nsaved {target}")


if __name__ == "__main__":
    args = [a for a in sys.argv[1:] if a != "--only-unlabelled"]
    if len(args) != 2:
        sys.exit(__doc__)
    main(*args, only_unlabelled="--only-unlabelled" in sys.argv)
