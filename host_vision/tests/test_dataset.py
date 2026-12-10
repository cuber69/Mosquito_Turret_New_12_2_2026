import contextlib
import io
import tempfile
import unittest
from pathlib import Path

from train_pipeline import DATA, NAMES, verify_dataset
from turret.config import ABORT_CLASSES, ENGAGE_CLASSES


class DatasetTests(unittest.TestCase):
    def test_names_match_interlock(self):
        self.assertEqual(set(NAMES), ENGAGE_CLASSES | ABORT_CLASSES)

    def check(self, label_text):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / "models").mkdir()
            (root / "models" / "data.yaml").write_text(DATA.read_text())
            for split in ("train", "val"):
                base = root / "datasets" / "turret_9class"
                (base / "images" / split).mkdir(parents=True)
                (base / "labels" / split).mkdir(parents=True)
                (base / "images" / split / "a.jpg").touch()
                (base / "labels" / split / "a.txt").write_text(label_text)
            with contextlib.redirect_stdout(io.StringIO()):
                return verify_dataset(root / "models" / "data.yaml")

    def test_complete_dataset(self):
        self.assertEqual(self.check("".join(f"{i} .5 .5 .1 .1\n" for i in range(9))), ([], []))

    def test_bad_labels_and_missing_classes(self):
        errors, warnings = self.check("9 .5 .5 .1 .1\n-1 .5 .5 .1 .1\n0 5 5 1 1\njunk\n")
        self.assertEqual(len(errors), 8)
        self.assertEqual(len(warnings), 18)


if __name__ == "__main__":
    unittest.main()
