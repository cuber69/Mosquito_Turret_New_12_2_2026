"""Verify, train, export and benchmark the 9-class sniper camera model.

usage: python train_pipeline.py --mode {verify-dataset,train,evaluate,export,benchmark}

evaluate scores the model on the test pictures, separately for pictures from your own
cameras (the number that matters) and downloaded ones. --weights picks another model.
"""
import argparse
import shutil
import sys
import time
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / "models" / "data.yaml"
WEIGHTS = ROOT / "models" / "turret_yolov8n.pt"
ENGINE = WEIGHTS.with_suffix(".engine")
# Partial-class models go here so they are never mistaken for the turret model.
PRACTICE = ROOT / "models" / "practice_partial.pt"
NAMES = ["mosquito", "midge", "lovebug", "wasp",
         "bee", "dragonfly", "cicada", "person", "animal"]
IMAGE_TYPES = {".jpg", ".jpeg", ".png", ".bmp", ".webp"}
IMBALANCE_RATIO = 0.1  # warn below this fraction of the largest class
OWN_CAMERA = ("webcam_", "sniper_")  # file name starts of the app's captures
MIN_TEST_BOXES = 100  # fewer than this and a score is too rough to trust


def verify_dataset(data=DATA):
    """Return (errors, warnings) after scanning the train and val labels."""
    data = Path(data)
    errors, warnings = [], []
    if not data.is_file():
        return [f"missing {data}"], warnings
    config = yaml.safe_load(data.read_text(encoding="utf-8")) or {}
    if config.get("names") != dict(enumerate(NAMES)):
        errors.append("class names or IDs in data.yaml differ from the locked mapping")

    for split in ("train", "val"):
        if split not in config:
            errors.append(f"data.yaml has no '{split}' entry")
            continue
        images = (data.parent / config[split]).resolve()
        labels = images.parent.parent / "labels" / images.name
        if not images.is_dir() or not labels.is_dir():
            errors.append(f"{split}: need folders {images} and {labels}")
            continue
        stems = {p.relative_to(images).with_suffix("") for p in images.rglob("*")
                 if p.suffix.lower() in IMAGE_TYPES}
        if not stems:
            errors.append(f"{split}: no images")
        counts = [0] * len(NAMES)
        unlabeled = set(stems)
        for path in sorted(labels.rglob("*.txt")):
            stem = path.relative_to(labels).with_suffix("")
            if stem not in stems:
                warnings.append(f"{split}: label without image: {path.name}")
                continue
            unlabeled.discard(stem)
            for number, line in enumerate(path.read_text(encoding="utf-8-sig").splitlines(), 1):
                if not line.strip():
                    continue
                where = f"{path.name}:{number}"
                try:
                    first, *rest = line.split()
                    class_id = int(first)
                    x, y, w, h = (float(v) for v in rest)
                except ValueError:
                    errors.append(f"{where}: expected 'class x y width height'")
                    continue
                if not 0 <= class_id < len(NAMES):
                    errors.append(f"{where}: class ID {class_id} out of range")
                elif not (0 <= x <= 1 and 0 <= y <= 1 and 0 < w <= 1 and 0 < h <= 1):
                    errors.append(f"{where}: box values must be normalised to 0..1")
                else:
                    counts[class_id] += 1

        print(f"{split}: {len(stems)} images, {len(unlabeled)} without labels (background)")
        for class_id, (name, count) in enumerate(zip(NAMES, counts)):
            print(f"  {class_id} {name:<10} {count}")
            if count == 0:
                warnings.append(f"{split}: MISSING class '{name}'")
            elif count < IMBALANCE_RATIO * max(counts):
                warnings.append(f"{split}: '{name}' is badly under-represented ({count})")
    return errors, warnings


def report(errors, warnings):
    for label, items in (("WARNING", warnings), ("ERROR", errors)):
        for item in items[:30]:
            print(f"{label}: {item}")
        if len(items) > 30:
            print(f"... {len(items) - 30} more {label.lower()}s")


def train(args):
    errors, warnings = verify_dataset()
    report(errors, warnings)
    if errors:
        sys.exit("fix the dataset errors before training")
    # The interlock only checks class names, so an untrained abort class would pass it.
    partial = any("MISSING" in w for w in warnings)
    if partial and not args.allow_missing_classes:
        sys.exit("a class has no examples; use --allow-missing-classes for experiments only")

    from ultralytics import YOLO
    model = YOLO("yolov8n.pt")  # downloaded on first use
    model.train(data=str(DATA), imgsz=320, batch=16, workers=4, epochs=100, patience=20,
                device=0, scale=0.6, mosaic=1.0, fliplr=0.5, hsv_v=0.3, degrees=15.0,
                amp=not args.no_amp, project=str(ROOT / "models" / "runs"), name="turret")
    target = PRACTICE if partial else WEIGHTS
    shutil.copy2(model.trainer.best, target)
    print(f"saved {target}")


def evaluate(args):
    """Print test-picture scores per class, for own-camera and downloaded pictures."""
    import tempfile
    import torch
    from ultralytics import YOLO
    weights = Path(args.weights) if args.weights else (WEIGHTS if WEIGHTS.is_file() else PRACTICE)
    if not weights.is_file():
        sys.exit(f"missing {weights}; train first")
    config = yaml.safe_load(DATA.read_text(encoding="utf-8"))
    images = (DATA.parent / config["test"]).resolve()
    labels = images.parent.parent / "labels" / images.name
    pictures = sorted(p for p in images.iterdir() if p.suffix.lower() in IMAGE_TYPES)
    groups = {"your cameras": [p for p in pictures if p.name.startswith(OWN_CAMERA)],
              "downloaded": [p for p in pictures if not p.name.startswith(OWN_CAMERA)]}
    model = YOLO(str(weights))
    print(f"model: {weights.name}")
    for group, members in groups.items():
        boxes = [0] * len(NAMES)
        for picture in members:
            label = labels / f"{picture.stem}.txt"
            for line in label.read_text(encoding="utf-8-sig").splitlines() if label.is_file() else []:
                if line.strip():
                    boxes[int(line.split()[0])] += 1
        print(f"\n{group}: {len(members)} test pictures")
        if not any(boxes):
            print("  no boxes to score")
            continue
        with tempfile.TemporaryDirectory() as tmp:
            for kind in ("images", "labels"):
                (Path(tmp) / kind / "test").mkdir(parents=True)
            for picture in members:
                shutil.copy2(picture, Path(tmp) / "images" / "test" / picture.name)
                label = labels / f"{picture.stem}.txt"
                if label.is_file():
                    shutil.copy2(label, Path(tmp) / "labels" / "test" / label.name)
            data = Path(tmp) / "data.yaml"
            data.write_text(yaml.safe_dump({"path": tmp, "train": "images/test",
                                            "val": "images/test", "test": "images/test",
                                            "names": dict(enumerate(NAMES))}))
            result = model.val(data=str(data), split="test", imgsz=320, workers=0, plots=False,
                               verbose=False, device=0 if torch.cuda.is_available() else "cpu",
                               project=str(Path(tmp) / "runs"))
        scored = list(result.box.ap_class_index)
        print(f"  {'class':<10}{'boxes':>6}{'found':>8}{'right':>8}")
        for class_id, name in enumerate(NAMES):
            if boxes[class_id] and class_id in scored:
                precision, recall, *_ = result.box.class_result(scored.index(class_id))
                rough = "  (too few boxes to trust)" if boxes[class_id] < MIN_TEST_BOXES else ""
                print(f"  {name:<10}{boxes[class_id]:>6}{recall:>8.0%}{precision:>8.0%}{rough}")
    print("\nfound: share of real boxes the model finds. right: share of its boxes that are real.")


def export(_args):
    if not WEIGHTS.is_file():
        sys.exit(f"missing {WEIGHTS}; train first")
    from ultralytics import YOLO
    made = Path(YOLO(str(WEIGHTS)).export(format="engine", imgsz=320, half=True, device=0))
    if made.resolve() != ENGINE:
        shutil.move(made, ENGINE)
    print(f"saved {ENGINE}")


def benchmark(args):
    model_path = ENGINE if ENGINE.is_file() else WEIGHTS
    if not model_path.is_file():
        sys.exit("no model found; train first")
    import numpy as np
    import torch
    from ultralytics import YOLO
    if not torch.cuda.is_available():
        sys.exit("CUDA is not available")

    model = YOLO(str(model_path), task="detect")
    frame = np.random.default_rng(0).integers(0, 256, (320, 320, 3), np.uint8)
    run = lambda: model.predict(frame, imgsz=320, half=True, device=0, verbose=False)[0]
    for _ in range(200):
        run()
    torch.cuda.synchronize()
    inference = []
    start = time.perf_counter()
    for _ in range(args.runs):
        inference.append(run().speed["inference"])
    torch.cuda.synchronize()
    total_ms = (time.perf_counter() - start) * 1000 / args.runs
    print(f"GPU: {torch.cuda.get_device_name(0)}\nmodel: {model_path.name}")
    print(f"inference only: {sum(inference) / len(inference):.2f} ms")
    print(f"end to end:     {total_ms:.2f} ms  ({1000 / total_ms:.0f} FPS)")


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--mode", required=True,
                        choices=["verify-dataset", "train", "evaluate", "export", "benchmark"])
    parser.add_argument("--allow-missing-classes", action="store_true")
    parser.add_argument("--no-amp", action="store_true",
                        help="disable mixed precision if GTX 16xx training gives NaN losses")
    parser.add_argument("--runs", type=int, default=200, help="timed benchmark passes")
    parser.add_argument("--weights", help="model to evaluate (default: the trained model)")
    args = parser.parse_args()
    if args.mode == "verify-dataset":
        errors, warnings = verify_dataset()
        report(errors, warnings)
        print(f"{len(errors)} errors, {len(warnings)} warnings")
        sys.exit(1 if errors else 0)
    {"train": train, "evaluate": evaluate, "export": export,
     "benchmark": benchmark}[args.mode](args)


if __name__ == "__main__":  # required for dataloader workers on Windows
    main()
