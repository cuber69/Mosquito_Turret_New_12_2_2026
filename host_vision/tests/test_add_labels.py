import tempfile
import unittest
import zipfile
from pathlib import Path

from add_labels import add


class AddLabelTests(unittest.TestCase):
    def test_new_then_update(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            captures = root / "datasets" / "captures"
            captures.mkdir(parents=True)
            archive = root / "e.zip"
            with zipfile.ZipFile(archive, "w") as z:
                for i in range(50):
                    (captures / f"a_{i:02}.png").touch()
                    z.writestr(f"labels/train/a_{i:02}.txt", "0 .5 .5 .1 .1\n")
                z.writestr("labels/train/gone.txt", "0 .5 .5 .1 .1\n")
            first = add(archive, root)
            self.assertEqual((first["added to train"], first["added to val"],
                              first["added to test"], first["picture not found"]),
                             (30, 10, 10, 1))
            second = add(archive, root)
            self.assertEqual((second["updated"], second["added to train"]), (50, 0))


    def test_empty_pictures_only_when_asked(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            captures = root / "datasets" / "captures"
            captures.mkdir(parents=True)
            for name in ("boxed", "empty"):
                (captures / f"{name}.png").touch()
            archive = root / "e.zip"
            with zipfile.ZipFile(archive, "w") as z:
                z.writestr("train.txt", "data/images/train/boxed.png\ndata/images/train/empty.png\n")
                z.writestr("labels/train/boxed.txt", "0 .5 .5 .1 .1\n")
            self.assertEqual(sum(add(archive, root).values()), 1)
            result = add(archive, root, include_empty=True)
            self.assertEqual(result["nothing here added to train"], 1)
            label = next((root / "datasets/turret_9class/labels").rglob("empty.txt"))
            self.assertEqual(label.read_bytes(), b"")


if __name__ == "__main__":
    unittest.main()
