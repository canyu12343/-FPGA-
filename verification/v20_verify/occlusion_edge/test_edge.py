"""Local analytic strips. No data readers, files, calibration captures or labels."""
from copy import deepcopy
import json
import unittest

from types import SimpleNamespace
from runtime import HERE, room, start
if __name__ == "__main__":
    start(synthetic=True)

import numpy as np
from scipy.special import ndtr

from geometry_v11 import measure
from geometry_v11.joint import lines
from geometry_v11.v20 import occlusion_edge as edge
from geometry_v11.v20.occlusion_edge.evidence import Plane
from geometry_v11.v20.occlusion_edge.region import ZERO
import ledger

CAM = dict(fx=600., fy=610., cx=320., cy=240., baseline_mm=36., d_cx=-1.25)


def model(mirror=False):
    c, s = np.cos(.73), np.sin(.73)
    m = -1. if mirror else 1.
    axes = np.array([[0., -1., 0.], [m*c, 0., s], [-m*s, 0., c]])
    size = np.array([210., 320., 180.])
    points = [18., 45., 950.] + (lines.COEFFICIENTS-.5)@(axes*size[:, None])
    return measure.geometry(size[[1, 2, 0]], points, CAM)


def scene(mirror=False, change=2.2, bg=7, held=None, flat=False, repeated=False):
    base = model(mirror)
    region = edge.Region.build(CAM, base)
    y = region.y.ravel()
    x = np.arange(640)[None, :]
    med = np.zeros((3, 480, 640), np.uint16)
    for k, dx in enumerate((change, change if held is None else held)):
        end = region.wall.corners[:, np.argmin(abs(region.wall.samples))]+dx*region.direction
        uv = lines.projection(end, CAM)
        frame = np.zeros((480, 640), dtype=[("left", "u1"), ("right", "u1")])
        for eye, name in enumerate(("left", "right")):
            u = x+eye*bg
            row = 0. if repeated else y[:, None]
            background = (74. if flat else
                          74.+24.*np.sin(1.03*u+.29*row)+19.*np.cos(.57*u-.186*row))
            signed = region.sign*(uv[eye, 0, 0]-x)
            alpha = ndtr(signed/np.sqrt(.8**2+1./12.))
            intensity = alpha*167.+(1.-alpha)*background
            frame[name][y] = np.rint(intensity+2.*k).astype(np.uint8)
        frame.flags.writeable = False
        if k == 0:
            first = frame
        coords = np.stack(np.broadcast_arrays(x, y[:, None]), axis=-1)
        foreground = region.wall.plane(coords, CAM)
        native = np.where(region.sign*(x-uv[0, 0, 0]) < 0., foreground, bg)
        med[k+1, y] = np.rint(64.*np.clip(native, 0., 95.)).astype(np.uint16)
    med[0] = med[1]
    med.flags.writeable = False
    return [first]*4+[frame]*4, CAM, base, SimpleNamespace(med=med, pairs=med > 0)


def accept(m):
    return m


class Geometry(unittest.TestCase):
    def test_inverse_affine_map(self):
        plane = Plane(.024, -.07, 30.)
        x, y = np.arange(10.)+250., np.arange(10.)+130.
        right = plane.source(0, x, y)
        np.testing.assert_allclose(plane.source(1, right, y), x)
        np.testing.assert_allclose(x-right, plane.disparity(x, y))

    def test_mirrored_edges_and_fixed_fold(self):
        for mirror in (False, True):
            base = model(mirror)
            region = edge.Region.build(CAM, base)
            self.assertEqual(region.target, 0 if mirror else 1)
            self.assertTrue((np.diff(region.y[:, 1]) >= 13).all())
            for idx in (ZERO-10, ZERO+10):
                candidate = region.model(idx)
                change = region.changes[idx]
                np.testing.assert_allclose(candidate["dims"], [320., 180.+change, 210.])
                shift = np.array(candidate["corners"])-region.original
                self.assertEqual(int((np.linalg.norm(shift, axis=1) < 1.e-8).sum()), 4)
                self.assertAlmostEqual(candidate["volume_cm3"]/base["volume_cm3"],
                                       1.+change/180.)
                self.assertFalse(candidate["accuracy_verified"])

    def test_recovery_and_controls(self):
        for mirror, change in ((False, 2.2), (True, -2.2), (False, -2.2), (True, 2.2)):
            frames, cam, base, evidence = scene(mirror, change)
            new, info = edge.estimate(frames, cam, base, evidence, accept)
            self.assertIsNot(new, base, (info["methods"], info.get("folds", [None])[0]))
            self.assertAlmostEqual(new["dims"][1]-base["dims"][1], change, delta=.25)
            self.assertTrue(info["discriminates"])
            self.assertEqual(len(info["folds"]), 3)
            self.assertTrue(all({*f["fits"]} == set(edge.METHODS) for f in info["folds"]))


class Veto(unittest.TestCase):
    def test_narrow_reveal_and_uniform_paint(self):
        for kwargs, expected in ((dict(bg=18), "narrow_reveal"),
                                 (dict(flat=True), "untextured_background")):
            args = scene(**kwargs)
            result, info = edge.estimate(*args, accept)
            self.assertIs(result, args[2])
            self.assertEqual(info["methods"]["transfer"], expected)
            self.assertFalse(info["complete"])

    def test_never_turn_missing_data_into_depth(self):
        f, cam, base, ev = scene()
        ev.pairs[1] = False
        result, info = edge.estimate(f, cam, base, ev, accept)
        self.assertIs(result, base)
        self.assertEqual(info["methods"]["transfer"], "missing_depth_jump")
        self.assertIs(edge.estimate(f[:7], cam, base, ev, accept)[0], base)

    def test_second_half_foreground_conflict(self):
        args = scene()
        ev = args[-1]
        med = ev.med.copy()
        region = edge.Region.build(CAM, args[2])
        x = region.sites(0, np.arange(9, 25))
        med[2, region.y[..., None], x] = 64*40
        ev.med = med
        result, info = edge.estimate(*args, accept)
        self.assertIs(result, args[2])
        self.assertEqual(info["methods"]["transfer"], "unconfirmed_depth_jump")

    def test_held_contradicts_or_no_motion(self):
        for kwargs in (dict(held=-2.2), dict(change=0.)):
            args = scene(**kwargs)
            result, info = edge.estimate(*args, accept)
            self.assertIs(result, args[2])
            self.assertNotEqual(info["methods"]["transfer"], "used")

    def test_controls_cannot_become_output(self):
        f, cam, base, ev = scene()
        proposals, info = edge.trials(f, cam, base, ev, accept)
        self.assertIn("transfer", proposals)
        info["discriminates"] = False
        self.assertIs(edge.choose(base, proposals, info), base)
        self.assertIs(edge.choose(base, {"ramp": proposals["transfer"]}, info), base)

    def test_indistinguishable_shuffle_vetoes_apparent_gain(self):
        args = scene(repeated=True)
        result, info = edge.estimate(*args, accept)
        self.assertEqual(info["methods"]["transfer"], "used")
        self.assertTrue(info["complete"])
        self.assertFalse(info["discriminates"])
        self.assertIs(result, args[2])

    def test_held_transfer_cannot_move_training_solution(self):
        ok = scene()
        bad = scene(held=-2.2)
        first = edge.trials(*ok, accept)[1]
        second = edge.trials(*bad, accept)[1]
        self.assertEqual(first["width_changes_mm"], second["width_changes_mm"])
        self.assertEqual(first["methods"]["transfer"], "used")
        self.assertNotEqual(second["methods"]["transfer"], "used")

    def test_external_rejection_restores_original(self):
        def reject(_):
            raise ValueError("old_gate_rejected")
        args = scene()
        before = deepcopy(args[2])
        result, info = edge.estimate(*args, reject)
        self.assertEqual(info["methods"]["transfer"], "old_gate_rejected")
        self.assertIs(result, args[2])
        self.assertEqual(result, before)
        missing = dict(reason="no_geometry")
        self.assertIs(edge.estimate([], CAM, missing, None, accept)[0], missing)


class Protocol(unittest.TestCase):
    def test_replay_and_tampering(self):
        args = scene()
        proposals, info = edge.trials(*args, accept)
        self.assertLess(len(json.dumps(info, allow_nan=False)), 8192)
        record = ledger.row(args[2], proposals, info)
        decoded = json.loads(json.dumps(record, allow_nan=False))
        ledger.verify(decoded, CAM)
        self.assertEqual(ledger.decisions({"one": decoded})["changed"], 1)
        corrupt = deepcopy(decoded)
        corrupt["witness_policy"] = args[2]
        with self.assertRaisesRegex(ValueError, "changed_fallback"):
            ledger.verify(corrupt, CAM)
        corrupt = deepcopy(decoded)
        corrupt["info"]["folds"][1]["test"] = corrupt["info"]["folds"][1]["train"]
        with self.assertRaisesRegex(ValueError, "wrong_split"):
            ledger.verify(corrupt, CAM)
        corrupt = deepcopy(decoded)
        corrupt["info"]["width_changes_mm"]["transfer"] += 1.
        with self.assertRaisesRegex(ValueError, "wrong_width"):
            ledger.verify(corrupt, CAM)

    def test_all_refused(self):
        base = dict(reason="empty")
        proposals, info = edge.trials([], CAM, base, None, accept)
        row = ledger.row(base, proposals, info)
        ledger.verify(row, CAM)
        for key in ledger.ARMS:
            self.assertNotIn("dims", row[key])
        self.assertIs(row["witness_policy"], base)

    def test_aggregate_denominators_and_boundary(self):
        def success(w, v):
            return dict(rel_pct=[.2, w, .1, v, .2], pass_sides=w < 1.,
                        pass_all=max(w, v) < 1., tight=False)
        omitted = dict(pass_sides=False, pass_all=False, tight=False)
        cases = [dict(role="measured", tier=0, a=success(.3, 1.05), b=success(.4, .9)),
                 dict(role="earlier", tier=0, a=success(.9, .8), b=success(1., 1.1)),
                 dict(role="measured", tier=0, a=success(.7, .3), b=omitted),
                 dict(role="empty", a=dict(false=False), b=dict(false=False))]
        result = ledger.outcomes(cases, "a", "b", {0: 1.})
        self.assertEqual(result["volume"]["gain"], 1)
        self.assertEqual(result["width"]["loss"], 2)
        self.assertEqual(result["width"]["common"], 2)
        self.assertEqual(result["sides"]["n"], 3)
        self.assertEqual(result["five"]["n"], 2)
        self.assertEqual(ledger.outcomes([], "a", "b", {})["width"]["med_pct"], [])

    def test_driver_syntax_only(self):
        for name in ("predict_edge.py", "score_edge.py"):
            compile((HERE/name).read_bytes(), name, "exec")


if __name__ == "__main__":
    result = unittest.main(exit=False).result
    print(room(synthetic=True))
    raise SystemExit(not result.wasSuccessful())
