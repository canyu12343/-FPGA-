"""Tiny, temporary standard-library inputs. No scene runner or original artifacts."""
from hashlib import sha256
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import frozen as f


class Frozen(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory(dir=HERE)
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name).resolve()
        self.src, self.dst = self.root/"src", self.root/"dst"

    def test_only_pinned_imports_for_the_child(self):
        body = b"# import\n"
        name = "verification/fixture.py"
        f.put(self.src/name, body)
        with patch.object(f, "IMPORTS", {name: sha256(body).hexdigest()}):
            with self.assertRaisesRegex(RuntimeError, "child failure"):
                with f.import_files(self.src, self.dst):
                    self.assertEqual((self.dst/name).read_bytes(), body)
                    self.assertFalse((self.dst/name).samefile(self.src/name))
                    raise RuntimeError("child failure")
            self.assertFalse((self.dst/name).exists())
            f.put(self.dst/name, b"preexisting")
            with self.assertRaises(FileExistsError):
                with f.import_files(self.src, self.dst):
                    self.fail("must not overwrite another file")
            self.assertEqual((self.dst/name).read_bytes(), b"preexisting")

    def test_no_path_escape_or_redirect(self):
        for name in ("/a", "../escape", "x/../a", "D:/a", "x\\y", "a:b", "x//y"):
            with self.assertRaises(ValueError):
                f.direct(self.src, name)
        for code in ("1", "010", "AA", "../", "０１"):
            with self.assertRaises(ValueError):
                f.folder(code)

    def test_binary_source_and_exclusive_resume(self):
        body = b"# sample\r\n\xc3\xa9\n"
        source = self.src/"sample.py"
        f.put(source, body)
        f.put(source, body)
        self.assertEqual(f.source(self.src, "sample.py", sha256(body).hexdigest()), body)
        with self.assertRaisesRegex(ValueError, "source digest"):
            f.source(self.src, "sample.py", sha256(body.replace(b"\r", b"")).hexdigest())
        with self.assertRaisesRegex(ValueError, "existing file"):
            f.put(source, b"new")
        self.assertEqual(source.read_bytes(), body)

    def test_links_unwind_without_removing_previous_files(self):
        for name in ("a", "b"):
            f.put(self.src/name, b"source")
        f.put(self.dst/"b", b"existing")
        with self.assertRaises(FileExistsError):
            with f.linked(self.src, self.dst, ("a", "b")):
                self.fail("must fail before entering")
        self.assertFalse((self.dst/"a").exists())
        with self.assertRaisesRegex(RuntimeError, "stop"):
            with f.linked(self.src, self.dst, ("a",)):
                self.assertTrue((self.dst/"a").samefile(self.src/"a"))
                raise RuntimeError("stop")
        self.assertFalse((self.dst/"a").exists())
        self.assertEqual((self.src/"a").read_bytes(), b"source")
        self.assertEqual((self.dst/"b").read_bytes(), b"existing")

    def test_grade_requires_all_seven_sealed_outputs(self):
        code = "06"
        root = self.dst/f.folder(code)
        outputs = root/"prediction"
        for name in f.PAIRED:
            f.put(self.dst/f.V/"paired_lift"/name, b"# fixture")
        for name in f.ROWS:
            f.put(outputs/name, name.encode())
        book = dict(code=code, synthetic=True, physical=False, blind=False,
                    receipts={key:"dummy" for key in f.SLOTS})
        f.put(root/"catalogue.json", json.dumps(book).encode())
        record = dict(code=code, controls=f.A_TRIAL, synthetic=True, blind=False,
                      physical=False, publishable=False, accuracy_verified=False,
                      experiment="paired-height-500-v1", catalogue=f.digest(root/"catalogue.json"),
                      versions={k:sha256(b"# fixture").hexdigest() for k in f.PAIRED},
                      files={k:f.digest(outputs/k) for k in f.ROWS})
        f.put(outputs/"manifest.json", json.dumps(record).encode())
        seal = f.digest(outputs/"manifest.json")
        f.sealed(self.dst, code, seal)
        with self.assertRaises(FileNotFoundError):
            f.grade(self.src, self.dst, code, seal)
        f.put(self.dst/"sealed_prediction.sha256", seal.encode())
        with self.assertRaisesRegex(ValueError, "unsealed"):
            f.grade(self.src, self.dst, code, "0"*64)
        (outputs/"material_mid_1.json").write_bytes(b"changed")
        with self.assertRaisesRegex(ValueError, "prediction changed"):
            f.grade(self.src, self.dst, code, seal)
        self.assertFalse(self.src.exists())


if __name__ == "__main__":
    unittest.main()
