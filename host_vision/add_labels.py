"""Add or update labelled pictures from a CVAT "Ultralytics YOLO Detection" export.

usage: python add_labels.py EXPORT.zip [--include-empty]

Pictures are looked up by file name anywhere under datasets/. Pictures already in the
dataset keep their split and get the new labels. New ones are split in blocks of 10.

Pictures you left without boxes are skipped, unless you add --include-empty: then they
are added as "nothing here" pictures, which teach the model what is NOT a mosquito
(flies, specks, empty walls). Use it only when you have checked every picture in the
CVAT job: a picture you simply have not labelled yet would teach the model wrongly.
"""
import collections
import shutil
import sys
import zipfile
from pathlib import Path, PurePosixPath

ROOT = Path(__file__).resolve().parents[1]
SPLITS = ("train", "val", "test")
PATTERN = ("train", "train", "val", "train", "test")
TYPES = {".png", ".jpg", ".jpeg"}


def exported_labels(archive, include_empty):
    """Return {picture name: label bytes}; with include_empty, b"" for pictures without boxes."""
    labels = {PurePosixPath(n).stem: archive.read(n) for n in archive.namelist()
              if n.startswith("labels/") and n.endswith(".txt")}
    if include_empty:
        for listing in (n for n in archive.namelist() if "/" not in n and n.endswith(".txt")):
            for line in archive.read(listing).decode("utf-8", "replace").splitlines():
                stem = PurePosixPath(line.strip()).stem
                if stem:
                    labels.setdefault(stem, b"")
    return labels


def add(source, root=ROOT, include_empty=False):
    data = Path(root) / "datasets" / "turret_9class"
    placed = {p.stem: split for split in SPLITS
              for p in (data / "images" / split).glob("*") if p.suffix.lower() in TYPES}
    available = {}
    for path in (Path(root) / "datasets").rglob("*"):
        if path.suffix.lower() in TYPES and data not in path.parents:
            available.setdefault(path.stem, path)

    count = collections.Counter()
    with zipfile.ZipFile(source) as archive:
        labels = exported_labels(archive, include_empty)
    new = 0
    for stem in sorted(labels):  # file names only: no paths from the zip
        empty = "nothing here " if not labels[stem].strip() else ""
        if stem in placed:
            split = placed[stem]
            count[empty + "updated"] += 1
        elif stem in available:
            split = PATTERN[(new // 10) % len(PATTERN)]
            new += 1
            (data / "images" / split).mkdir(parents=True, exist_ok=True)
            shutil.copy2(available[stem], data / "images" / split / available[stem].name)
            count[empty + "added to " + split] += 1
        else:
            count["picture not found"] += 1
            continue
        (data / "labels" / split).mkdir(parents=True, exist_ok=True)
        (data / "labels" / split / f"{stem}.txt").write_bytes(labels[stem])
    return count


if __name__ == "__main__":
    args = [a for a in sys.argv[1:] if a != "--include-empty"]
    if len(args) != 1:
        sys.exit(__doc__)
    for key, value in add(args[0], include_empty="--include-empty" in sys.argv).items():
        print(f"{key}: {value}")
    print("next: python train_pipeline.py --mode verify-dataset")
