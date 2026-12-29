"""Tiny analytic stereo planes. No live, recorded, or rendered test sets."""
import ctypes as ct
import json
from pathlib import Path
import site
import sys
from types import SimpleNamespace
import unittest

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent), str(HERE.parent/"real_rim")]
if __name__ == "__main__":
    import memory_guard as mem
    mem.LIMIT = 170*mem.MiB
    mem.restrict()
    mask, system = ct.c_size_t(), ct.c_size_t()
    if (not mem.kernel.GetProcessAffinityMask(mem.this, ct.byref(mask), ct.byref(system))
            or not mem.kernel.SetProcessAffinityMask(mem.this, ct.c_size_t(mask.value & -mask.value))):
        raise ct.WinError()

import numpy as np
sys.path.append(site.getusersitepackages())
import cv2
cv2.setNumThreads(1)
from ground_check import compare


CAM = dict(width=168, height=108, fx=160., fy=163., cx=83., cy=53.,
           baseline_mm=16., d_cx=.3125)
FB = CAM["fx"]*CAM["baseline_mm"]


def plane(angle=.32, tilt=0.):
    n = np.array([tilt, -np.cos(angle), -np.sin(angle)])
    return SimpleNamespace(n=n/np.linalg.norm(n), h=105.)


def observations(optical, votes, *, flat=False, no_vote=False):
    """Generate right brightness via an inverse ray/plane intersection."""
    y, x = np.indices((CAM["height"], CAM["width"]))
    u, v = (x-CAM["cx"])/CAM["fx"], (y-CAM["cy"])/CAM["fy"]
    ur = u+CAM["d_cx"]/CAM["fx"]
    n, h = optical.n, optical.h
    inv_z = -(n[0]*ur+n[1]*v+n[2])/(h+n[0]*CAM["baseline_mm"])
    xl = x+CAM["d_cx"]+FB*inv_z

    def texture(t):
        if flat:
            return np.full_like(t, 97.)
        return 120.+34.*np.sin(.62*t+.1*y)+24.*np.cos(.36*t-.35*y)+17.*np.sin(.85*t)

    frames = []
    for gain in (.85, 1.1):
        pair = np.empty(y.shape, dtype=[("left", "u1"), ("right", "u1")])
        pair["left"] = np.rint(texture(x))
        pair["right"] = np.rint(gain*texture(xl)+5.)
        pair.flags.writeable = False
        frames.append(pair)
    nx, ny, nz = votes.n
    q = np.rint((CAM["d_cx"]-FB*(nx*u+ny*v+nz)/votes.h)*64.).clip(0, 6143)
    med = np.stack([q]*3).astype("u2")
    pairs = (med > 0) & (not no_vote)
    med.flags.writeable = pairs.flags.writeable = False
    return SimpleNamespace(med=med, pairs=pairs, items=(frames[1], *frames))


def lid(a, depth=48., clearance=35.):
    m = np.cross(a.n, [1., 0., 0.])
    axes = np.array([(a.h-clearance)*a.n, [60., 0., 0.], depth*m])
    c = 420.*m-a.h*a.n-[30., 0., 0.]+((np.arange(8)[:, None] & [1, 2, 4]) > 0)@axes
    left = c[:, :2]/c[:, 2:]*[CAM["fx"], CAM["fy"]]+[CAM["cx"], CAM["cy"]]
    right = left.copy()
    right[:, 0] -= FB/c[:, 2]+CAM["d_cx"]
    return dict(corners=c, left=left, right=right)


class Check(unittest.TestCase):
    def test_optics_disagree_with_native_votes_and_swap(self):
        a, b = plane(tilt=.09), plane(.35, tilt=.08)
        ev = observations(a, b)
        ab = compare(ev, CAM, a, b)
        ba = compare(ev, CAM, -b.n*FB/b.h, dict(normal=a.n, height_mm=a.h))
        json.dumps(ab, allow_nan=False)
        v, w = ab["lower"], ba["lower"]
        self.assertGreater(v["q6_adv_b_px"], 0.)
        self.assertGreater(v["control_drop"], 0.)
        self.assertGreater(v["paired_a"], v["paired_b"])
        self.assertGreater(v["q6_b_photo_a"], v["common"]*.95)
        self.assertEqual(v["q6_b_photo_a"], w["q6_a_photo_b"])
        for field in ("adv_b_half1", "adv_b_half2", "disparity_step_px", "q6_adv_b_px"):
            self.assertAlmostEqual(v[field], -w[field], places=10)
        for field in ("adv_b_half1", "adv_b_half2"):
            self.assertLess(v[field], 0.)
        self.assertEqual(v["optical"], w["optical"])
        self.assertFalse(ab["hull_known"])

    def test_exposures_disagree_never_vote_together(self):
        a, b = plane(), plane(.35)
        ev, other = observations(a, b), observations(b, b)
        ev.items = (other.items[0], ev.items[1], other.items[2])
        v = compare(ev, CAM, a, b)["lower"]
        self.assertLess(v["adv_b_half1"], 0.)
        self.assertGreater(v["adv_b_half2"], 0.)
        self.assertGreater(v["common"], 0)
        self.assertEqual(v["paired_a"]+v["paired_b"], 0)

    def test_absent_votes_flat_motion_and_exact_ties(self):
        a, b = plane(), plane(.35)
        ev = observations(a, b, no_vote=True)
        ab = compare(ev, CAM, a, b)
        self.assertEqual(ab["lower_no_vote"], ab["lower"])
        self.assertGreater(ab["lower"]["optical"], 0)
        self.assertNotIn("q6_adv_b_px", ab["lower"])
        tie = compare(ev, CAM, a, a)["lower"]
        self.assertEqual(tie["paired_a"]+tie["paired_b"], 0)
        flat = compare(observations(a, b, flat=True), CAM, a, b)["lower"]
        self.assertEqual(flat["optical"], 0)
        self.assertNotIn("adv_b_half1", flat)
        zones = SimpleNamespace(excluded=np.ones(ev.med.shape[1:], bool))
        self.assertEqual(compare(ev, CAM, a, b, zones=zones)["lower"]["tiles"], 0)

    def test_fixed_ray_derivative_masks_and_depth_comparison(self):
        a, b = plane(), plane(.320001)
        ev = observations(a, b)
        ab = compare(ev, CAM, a, b, lid_a=lid(a), lid_b=lid(b, 49.))
        json.dumps(ab, allow_nan=False)
        self.assertTrue(ab["hull_known"])
        self.assertGreater(ab["excluded_pixels"], 0)
        self.assertGreater(ab["below_hull"]["tiles"], 0)
        self.assertGreater(ab["below_base"]["tiles"], 0)
        self.assertLess(ab["below_base"]["tiles"], ab["below_hull"]["tiles"])
        r = ab["lid"]
        self.assertLess(r["a_closure_mm"], 1.e-8)
        self.assertAlmostEqual(r["pitch_mm_per_degree"],
                               r["fixed_ray_delta_mm"]/ab["pitch_delta_deg"], delta=.001)
        self.assertAlmostEqual(r["actual_lid_delta_mm"], 1.)
        self.assertAlmostEqual(r["depth_axis_change_deg"], ab["pitch_delta_deg"])
        shallow = compare(ev, CAM, a, b, lid_a=lid(a, clearance=15.))["lid"]
        self.assertGreater(abs(shallow["pitch_mm_per_degree"]), abs(r["pitch_mm_per_degree"]))


if __name__ == "__main__":
    run = unittest.main(exit=False)
    print(mem.peak())
    raise SystemExit(0 if run.result.wasSuccessful() else 1)
