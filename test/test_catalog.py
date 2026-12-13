"""Private trees must be excluded before hashing, including their children."""
import hashlib
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import catalog


class Catalog(unittest.TestCase):
    def test_boundaries_and_integrity(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory).resolve()
            for name in ("public", "private", ".git"):
                (root / name).mkdir()
                (root / name / "item").write_bytes(b"sample")
            rows = list(catalog.inventory(root, ["private"]))
            self.assertEqual([row["path"] for row in rows], ["public", "public/item"])
            manifest = root / "manifest"
            digest = hashlib.sha256(b"sample").hexdigest()
            manifest.write_text(f"{digest}  public/item\n")
            self.assertEqual(catalog.verify(root, manifest), 1)
            (root / "public/item").write_bytes(b"changed")
            with self.assertRaisesRegex(ValueError, "checksum"):
                catalog.verify(root, manifest)
            with self.assertRaisesRegex(ValueError, "invalid manifest"):
                catalog.verify(root / "private", manifest)
