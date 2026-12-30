"""Bounded numerical checks. Synthetic sparse patches only, no stored data."""
from dataclasses import replace
from hashlib import sha256
import json
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent/"flex_face"))
import _serial

if __name__ == "__main__":
    _serial.start(synthetic=True)
import numpy as np

from geometry_v11.v20 import floor_anchor as api, hd, hd_probe, rigid, constrained
from geometry_v11.v20.constrained import ground, readout
from geometry_v11.v20.floor_anchor import support as s, optic, geometry

CAM = dict(fx=920., fy=910., cx=640., cy=310., width=1280, height=720,
           d_cx=-1.25, baseline_mm=70.)
UP = rigid.unit(np.array([.015, -1., -.1]))
HEIGHT = 540.
IDS = np.flatnonzero(np.isin(s.X, [144, 176, 272, 304, 944, 976, 1072, 1104, 1200, 1232])
                     & (s.Y >= 336) & ((s.Y-336) % 64 == 0))


def images(scale, tilt=(0., 0.), flat=False):
    # A small analytic signal evaluated only inside sixty 15x15 patches.
    # The midpoint texture is common, both integer sensors sample independently.
    up = rigid.unit(UP+np.array([tilt[0], 0., tilt[1]]))
    f, b = CAM["fx"], CAM["baseline_mm"]
    h = scale*(HEIGHT+UP[0]*b/2.)-up[0]*b/2.
    q = s.prediction(CAM, up, h)
    meas = np.zeros(s.SHAPE, "<u2")
    meas[:, IDS] = np.rint(128.*q[IDS])
    a = np.zeros(hd_probe.HD, np.uint8)
    c = np.zeros_like(a)
    di, dj = np.mgrid[-7:8, -7:8]
    y = s.Y[IDS, None, None]+di
    for eye, img in enumerate((a, c)):
        x = s.X[IDS, None, None]+dj-eye*np.rint(q[IDS, 0]).astype(int)[:, None, None]
        phase = CAM["d_cx"]-f*b/h*(up[0]*(x-CAM["cx"])/f
                                     + up[1]*(y-CAM["cy"])/CAM["fy"]+up[2])
        midpoint = x + (eye-.5)*phase/(1.+eye*up[0]*b/h)
        value = 110.+35.*np.sin(.56*midpoint+.31*y)+23.*np.cos(.86*midpoint-.38*y)
        img[y, x] = 128 if flat else np.rint(value*(1.-.12*eye)+8.*eye)
    return [a, c], meas


def observations(scale=.993, **kwargs):
    eyes, q = images(scale, **kwargs)
    check = [a+np.uint8(3) for a in eyes]
    visit_list, support_list = [], []
    ex = rigid.unit([1., 0., 0.]-UP[0]*UP)
    ey = np.cross(UP, ex)
    for i, phi in enumerate(np.deg2rad([17., 41., 70.])):
        x = ex*np.cos(phi)+ey*np.sin(phi)
        y = np.cross(UP, x)
        center = np.array([50.+10.*i, 0., 2150.+20.*i])
        center[1] = (125.-HEIGHT-center@UP)/UP[1]
        points = center + rigid.BITS @ np.stack([250.*UP, 340.*x, 220.*y])
        item = dict(hd_probe.geometry(dict(corners=points), CAM), method="walls")
        ids = tuple(range(16*i, 16*(i+1)))
        visit = readout.Visit(CAM, ids, item, True, "ok", (object(),), None, eyes, check)
        visit_list.append(visit)
        support_list.append(s.Support(ids, s.picture_id(visit), q.tobytes()))
    return visit_list, support_list


def fixture(scale=.993, **kwargs):
    visits, supports = observations(scale, **kwargs)
    # Dummy factor has only the metadata consumed by Visit.describe().
    from types import SimpleNamespace
    visits = [replace(v, constraints=(SimpleNamespace(axis=1, observed=[0.], cells=1),))
              for v in visits]
    layout = ground.Ground.make(visits)
    joint = ground.describe(layout, layout.start, visits, CAM)
    linked = dict(**joint, reason="ok", transfer="ok")
    doc = dict(cam=CAM, diagnostic_only=True, continuity={"additional_veto": False},
               independent=[v.describe() for v in visits], fits=dict(linked=linked))
    body = json.dumps(hd._plain(doc), sort_keys=True).encode()
    return visits, constrained.Plan(body, sha256(body).hexdigest()), supports


class PrintStub:
    def __init__(self, error=0.):
        self.error = error

    @staticmethod
    def trace():
        return [(axis, eye, axis, axis+1, 5) for axis in (0, 1) for eye in (0, 1)]

    def errors(self, p):
        return np.full(80, self.error)


class Physical(unittest.TestCase):
    def test_signed_scale_and_midpoint(self):
        visits, old, _ = fixture()
        layout, cam, p, boxes = geometry.recover(visits, old.unpack())
        ref = np.stack([b["corners"] for b in boxes])
        m = np.array([cam["baseline_mm"]*.5, 0., 0.])
        for scale in (.992, 1., 1.008):
            new = geometry.rescale(layout, p, cam, scale)
            np.testing.assert_allclose(layout.vertices(new), m+scale*(ref-m), atol=1.e-7)
            np.testing.assert_allclose(new[6::3], p[6::3])
            q0 = s.prediction(cam, UP, p[3])[IDS]
            x0 = s.XX[IDS]-.5*q0
            dot = (UP[0]*(x0-cam["cx"]+.5*cam["d_cx"])/cam["fx"]
                   + UP[1]*(s.YY[IDS]-cam["cy"])/cam["fy"] + UP[2])
            disparity = cam["d_cx"]-cam["fx"]*cam["baseline_mm"]*dot/(new[3]+UP@m)
            np.testing.assert_allclose(disparity, cam["d_cx"]+(q0-cam["d_cx"])/scale)

    def test_half_median(self):
        q = np.array([[64, 1, 11], [128, 0, 21], [192, 0, 31], [256, 0, 41]], np.uint16)
        flags = np.full_like(q, 2, dtype=np.uint8)
        flags[-1, 2] = 0x12
        np.testing.assert_array_equal(s.half(q, flags), [320, 0, 42])

    def test_ambiguous_or_missing_texture(self):
        curve = np.tile(np.sin(np.pi*optic.GRID)**2, (40, 1))
        with self.assertRaisesRegex(ValueError, "competing_minimum"):
            optic.minimum(curve)
        visits, old, floor = fixture(flat=True)
        trial = api.estimate(visits, old, floor)
        self.assertEqual(trial.reason, "low_horizontal_texture")
        self.assertIs(trial.plan, old)

    def test_cross_scale_and_rebuild(self):
        for scale in (.993, 1.007):
            visits, old, floors = fixture(scale)
            with patch.object(ground.Ground, "print_net", return_value=PrintStub()):
                trial = api.estimate(visits, old, floors)
            self.assertTrue(trial.proposed, (trial.reason, trial.audit))
            self.assertAlmostEqual(trial.scale, scale, delta=.0006)
            self.assertEqual(len(trial.audit["folds"]), 6)
            self.assertTrue(all(d["gain"] > 0. for d in trial.audit["folds"]))
            self.assertEqual(trial.plan.unpack()["floor_anchor"]["source"], old.digest)
            a = old.unpack()["fits"]["linked"]["candidates"]
            b = trial.plan.unpack()["fits"]["linked"]["candidates"]
            for before, after in zip(a, b, strict=True):
                self.assertAlmostEqual(after["volume_cm3"]/before["volume_cm3"], trial.scale**3)
                self.assertAlmostEqual(after["rig_range_mm"]/before["rig_range_mm"], trial.scale)
                self.assertFalse(after["accuracy_verified"])


class Rejections(unittest.TestCase):
    def test_cancelling_rolls(self):
        visits, old, floor = fixture()
        for i, sign in enumerate((1., -1.)):
            eyes, _ = images(.993, (sign*.0014, 0.))
            visits[i] = replace(visits[i], check=eyes)
            floor[i] = replace(floor[i], images=s.picture_id(visits[i]))
        trial = api.estimate(visits, old, floor)
        self.assertEqual(trial.reason, "angular_floor_conflict_horizontal")
        self.assertIs(trial.plan, old)

    def test_ground_pitch_and_roll(self):
        for tilt in ((.0014, 0.), (0., .0009)):
            visits, old, floor = fixture(tilt=tilt)
            with patch.object(ground.Ground, "print_net", return_value=PrintStub()):
                trial = api.estimate(visits, old, floor)
            self.assertTrue(trial.reason.startswith("angular_floor_conflict"), trial.reason)
            self.assertIs(trial.plan, old)
            self.assertEqual(trial.scale, 1.)

    def test_unresolved_when_scale_is_one(self):
        trial = api.estimate(*fixture(1.))
        self.assertEqual(trial.reason, "unresolved_scale")
        self.assertFalse(trial.proposed)

    def test_held_half_cannot_refit(self):
        visits, old, floor = fixture()
        contrary, _ = images(1.007)
        visits[1] = replace(visits[1], check=contrary)
        floor[1] = replace(floor[1], images=s.picture_id(visits[1]))
        trial = api.estimate(visits, old, floor)
        self.assertEqual(trial.reason, "held_floor_not_improved")
        self.assertIs(trial.plan, old)
        self.assertAlmostEqual(trial.audit["trial_scale"], .993, delta=.0006)

    def test_missing_check_returns(self):
        visits, old, floor = fixture()
        zero = bytes(len(floor[0].medians)//2)
        floor[1] = replace(floor[1], medians=floor[1].medians[:len(zero)] + zero)
        trial = api.estimate(visits, old, floor)
        self.assertEqual(trial.reason, "held_native_coverage")
        self.assertIs(trial.plan, old)

    def test_print_disagreement(self):
        visits, old, floor = fixture()
        with patch.object(ground.Ground, "print_net", return_value=PrintStub(2.)):
            trial = api.estimate(visits, old, floor)
        self.assertEqual(trial.reason, "print_disagreement")
        self.assertIs(trial.plan, old)

    def test_incomplete_or_unbound(self):
        visits, old, floor = fixture()
        for evidence in (None, floor[:2], floor[::-1]):
            trial = api.estimate(visits, old, evidence)
            self.assertIs(trial.plan, old)
            self.assertFalse(trial.proposed)
        altered = replace(old, payload=old.payload+b" ")
        self.assertEqual(api.estimate(visits, altered, floor).reason, "changed_plan")
        visits[0].train[0][0, 0] = 1
        self.assertEqual(api.estimate(visits, old, floor).reason, "different_support")

    def test_sample_no_frame_retention(self):
        visits, old, _ = fixture()
        v = visits[0]
        self.assertNotEqual(api.sample([], v).reason, "ok")
        q = np.broadcast_to(np.uint16(1280), hd_probe.HD)
        flags = np.broadcast_to(np.uint8(2), hd_probe.HD)
        frame = dict(disp_q=q, conf=flags)
        with patch.object(s.still_fast, "inspect", return_value=v.signatures):
            item = api.sample([frame]*8, v)
        np.testing.assert_array_equal(item.bind(v), np.full(s.SHAPE, 20.))
        self.assertEqual(len(item.medians), 17600)
        self.assertIs(api.estimate(visits, old, [item]*3).plan, old)

    def test_two_historical_vetoes(self):
        with patch.object(ground.Ground, "print_net", return_value=PrintStub()):
            trial = api.estimate(*fixture())
        self.assertTrue(trial.proposed)
        for a, b in ((False, True), (True, False), (True, True)):
            reviews = [dict(accepted=ok, reason="ok" if ok else "live_veto") for ok in (a, b)]
            with patch.object(constrained, "review", side_effect=reviews) as call:
                status = api.review(trial, (), independent=True)
            self.assertEqual(call.call_count, 2)
            self.assertFalse(status["accepted"] or status["accuracy_verified"]
                             or status["metric_authorized"] or status["identity_verified"])
            self.assertEqual(status["used"], a and b, status)
            self.assertEqual(status["selected"], (trial.plan if a and b else trial.original).digest)
        status = api.review(trial, (), independent=False)
        self.assertFalse(status["used"])
        self.assertEqual(status["selected"], trial.original.digest)

    def test_original_review_protocol(self):
        with patch.object(ground.Ground, "print_net", return_value=PrintStub()):
            trial = api.estimate(*fixture())
        # Distinct scalar-backed planes prevent allocating nine full packets.
        def row():
            q = np.broadcast_to(np.array([1280], dtype=np.uint16), hd_probe.HD)
            f = np.broadcast_to(np.array([2], dtype=np.uint8), hd_probe.HD)
            return q, f
        packets = [[row() for _ in range(3)] for _ in range(3)]
        proof = dict(strict=True, original={"legacy_ok": True}, reason="ok")
        with patch.object(constrained, "_one", return_value=proof) as check:
            status = api.review(trial, packets, independent=True)
        self.assertTrue(status["used"], status["reason"])
        self.assertEqual(check.call_count, 12)
        self.assertEqual(status["candidate"]["detail"]["frozen"], trial.plan.digest)
        self.assertFalse(status["accepted"])
        trial.audit["source"] = "changed"
        with patch.object(constrained, "_one", return_value=proof):
            status = api.review(trial, packets, independent=True)
        self.assertEqual(status["reason"], "different_trial")
        self.assertFalse(status["used"])


if __name__ == "__main__":
    result = unittest.main(exit=False).result
    print(_serial.room(synthetic=True))
    raise SystemExit(not result.wasSuccessful())
