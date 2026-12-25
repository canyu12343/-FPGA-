"""Audit the E97 source relocation using only published source, no field data."""
from copy import deepcopy
from hashlib import sha256
from pathlib import Path
import unittest

import e97_archive as archive


HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
HOST = ROOT / "software/host_pc"
GEOM = HOST / "geometry_v11"
NATIVE = {"face_native", "grid_cache", "line_native", "optical_native",
          "parcel_native", "radiometry", "surface_native", "table_native"}


def manifests(old):
    """Replay just the audited path/line-ending edits in memory."""
    def entries(files, relative=False):
        out = {}
        for p in files:
            name = p.relative_to(ROOT).as_posix() if relative else p.name
            data = p.read_bytes()
            if old:
                name = name.removeprefix("software/").replace("verification/v11_verify/", "docs/v11_verify/")
                if p.stem in NATIVE:
                    data = data.replace(b"ROOT=HERE.parents[3]", b"ROOT=HERE.parents[2]")
                elif p.stem == "queued_reader":
                    data = data.replace(b"ROOT=HERE.parents[2]", b"ROOT=HERE.parents[1]")
                elif p.stem in {"dev_pixels", "field_predict", "field_lab_predict"}:
                    data = data.replace(b"software/host_pc", b"host_pc")
                    data = data.replace(b"verification/v10_verify", b"docs/v10_verify")
                elif p.stem in {"tangent_cuboid_v9", "udp_contest_v9"}:
                    data = data.replace(b"\r\n", b"\n")[:-1] + b"\r\n"
            out[name] = sha256(data).hexdigest()
        return out

    helpers = ("field_registration", "field_receipts", "hallway_audit",
               "hallway_replay", "dev_pixels", "field_predict")
    scripts = entries([*GEOM.glob("*.py"), *(HERE / (s+".py") for s in helpers)], relative=True)
    geom = ("field_rim", "field_support", "panels", "upright", "facet_edges", "measure",
            "field_triplet", "burst")
    baseline = entries([*(GEOM / (s+".py") for s in geom), HERE / "field_terminal_predict.py",
                        HERE / "hallway_replay.py", HOST / "udp_contest_v9.py", HOST / "tangent_cuboid_v9.py"])
    lab = entries([*(GEOM / "field_lab").glob("*.py"), HERE / "field_lab_predict.py", HERE / "field_gauges.py"])
    return dict(core=dict(scripts=scripts, baseline=baseline, python="test"), lab=lab, binary={"test": "dll"})


class TestE97Archive(unittest.TestCase):
    def test_pinned_pair(self):
        old, new = manifests(True), manifests(False)
        self.assertTrue(archive.same_lab(old, new))
        self.assertFalse(archive.same_lab(new, old))
        self.assertFalse(archive.same_lab(old, old))
        self.assertFalse(archive.same_lab(new, new))

    def test_both_sides_fail_closed(self):
        original = [manifests(True), manifests(False)]
        for i in range(2):
            for path in (("core", "scripts"), ("core", "baseline"), ("lab",), ("binary",)):
                for fault in ("add", "remove", "change"):
                    pair = deepcopy(original)
                    group = pair[i]
                    for key in path:
                        group = group[key]
                    name = next(iter(group))
                    if fault == "remove":
                        del group[name]
                    else:
                        group["new" if fault == "add" else name] = "altered"
                    self.assertFalse(archive.same_lab(*pair), (i, path, fault))
            pair = deepcopy(original)
            pair[i]["core"]["python"] = "other"
            self.assertFalse(archive.same_lab(*pair))

    def test_report_and_scorer(self):
        old = dict(scoring_sha=archive.SCORER[0], measured={"index_sha": "unchanged"})
        new = dict(old, scoring_sha=sha256((HERE / "field_lab_score.py").read_bytes()).hexdigest())
        self.assertTrue(archive.same_inputs(old, new))
        self.assertFalse(archive.same_inputs(dict(old, scoring_sha="bad"), new))
        self.assertFalse(archive.same_inputs(old, dict(new, scoring_sha="bad")))
        self.assertFalse(archive.same_inputs(old, dict(new, measured={"index_sha": "other"})))


if __name__ == "__main__":
    unittest.main()
