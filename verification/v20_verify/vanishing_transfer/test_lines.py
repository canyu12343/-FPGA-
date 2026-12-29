"""Analytic pinhole transfers only. No camera, files, or measured inputs."""
from dataclasses import replace
import json
import os
import unittest

for key in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS", "NUMEXPR_NUM_THREADS"):
    os.environ[key] = "1"
if __name__ == "__main__" and os.name == "nt":
    import ctypes as ct
    kernel = ct.WinDLL("kernel32", use_last_error=True)
    kernel.GetCurrentProcess.restype = ct.c_void_p
    handle = ct.c_void_p(kernel.GetCurrentProcess())
    mask, system = ct.c_size_t(), ct.c_size_t()
    if (not kernel.GetProcessAffinityMask(handle, ct.byref(mask), ct.byref(system))
            or not kernel.SetProcessAffinityMask(handle, ct.c_size_t(mask.value & -mask.value))):
        raise ct.WinError()

import numpy as np
from lines import Link, Plane, audit, evaluate


def example(bias, tilt=.0028, *, step=8, ratio=.5):
    # Plane in first camera is yawed such that Z(X) = Z0 - tan(yaw)*X.
    # A second view is frontal. Project the same physical print points
    # independently into both cameras, then fit exact affine disparities.
    fx, baseline, depth = 280., 22.5, 350.
    y, x = np.mgrid[-128:129:step, -184:185:step].reshape(2, -1)
    z = depth/(1.+tilt*x)
    physical_x = x*z/fx*np.hypot(1., tilt*fx)
    physical_y = y*z/fx
    z2 = depth/ratio
    u = np.c_[x, y]+[320., 240.]
    v = np.c_[physical_x, physical_y]*fx/z2+[320., 240.]
    origin = np.array([[1., 0., 320.], [0., 1., 240.], [0., 0., 1.]])
    h = origin@np.array([[ratio*np.hypot(1., tilt*fx), 0., 0.],
                         [0., ratio, 0.], [tilt, 0., 1.]])@np.linalg.inv(origin)
    first = np.linalg.lstsq(np.c_[u, np.ones(len(u))], fx*baseline/z+bias, rcond=None)[0]
    second = np.array([0., 0., fx*baseline/z2+bias])
    for data in (first, second, u, v, h):
        data.flags.writeable = False
    return Link(0, 1, Plane(first, u), Plane(second, v), h)


def reverse(link):
    return Link(link.j, link.i, link.second, link.first, -4.*np.linalg.inv(link.H))


class Transfer(unittest.TestCase):
    def test_both_signs_and_projective_scale(self):
        for bias in (-.32, .26):
            link = example(bias)
            ab, ba = audit([link]), audit([reverse(link)])
            json.dumps(ab, allow_nan=False)
            for row in (ab, ba):
                self.assertTrue(row["ok"], row)
                self.assertAlmostEqual(row["bias_px"], bias, places=9)
                self.assertTrue(row["resolved_from_zero"])
                self.assertLess(row["fit"]["p90_px"], 1.e-9)
            self.assertAlmostEqual(ab["sigma_px"], ba["sigma_px"], places=9)
            self.assertLess(evaluate([link], bias)["rms_px"], evaluate([link], 0.)["rms_px"])

    def test_unbiased(self):
        row = audit([example(0.)])
        self.assertTrue(row["ok"], row)
        self.assertFalse(row["resolved_from_zero"])
        self.assertAlmostEqual(row["bias_px"], 0., places=9)

    def test_low_rank_and_weak(self):
        for angle, why in ((0., "rank"), (.00008, "insufficient_precision")):
            row = audit([example(.1, angle, step=16)])
            self.assertEqual(row["reason"], why, row)
            self.assertIsNone(row["bias_px"])
        edge = example(.2, step=16)
        line = replace(edge.first, xy=edge.first.xy[:8])
        self.assertEqual(audit([replace(edge, first=line)])["reason"], "line_only")

    def test_repeated_data(self):
        edge = example(.2, step=16)
        for copy in (edge, reverse(edge), replace(edge, i=2, j=3)):
            self.assertEqual(audit([edge, copy])["reason"], "repeated_link")
        twice = replace(edge.first, xy=np.repeat(edge.first.xy, 2, axis=0))
        self.assertEqual(audit([replace(edge, first=twice)])["reason"], "repeated_site")

    def test_different_visits_and_wrong_match(self):
        first = example(.23)
        second = replace(example(.23, tilt=-.0026), i=2, j=3)
        row = audit([first, second])
        self.assertTrue(row["ok"], row)
        self.assertEqual((row["visits"], row["pairs"]), (4, 2))
        # A valid image transform can still belong to the wrong print plane.
        wrong = replace(second, second=replace(second.second,
                        coeff=second.second.coeff+np.array([0., .006, -1.44])))
        row = audit([first, wrong])
        self.assertEqual(row["reason"], "inconsistent_transfer", row)
        self.assertIsNone(row["bias_px"])

    def test_boundary_and_disjoint(self):
        edge = example(1.3, step=16)
        self.assertEqual(audit([edge])["reason"], "boundary")
        bad = np.array([[1., 0., 600.], [0., 1., 0.], [0., 0., 1.]])
        self.assertEqual(audit([replace(edge, H=bad)])["reason"], "few_common_sites")

    def test_two_valid_roots_not_one_estimate(self):
        for distance in (.5, .0009):
            with self.subTest(separation=distance):
                self.check_roots(distance)

    def check_roots(self, t):
        # Construct H with m_a = H^T m_b and also
        # m_a-t*e = k H^T (m_b-t*e). Include two roots within one grid step.
        edge = example(0., step=16)
        k, e = 1.-.05*t, np.array([0., 0., 1.])
        m = np.array([.008, .003, 6.])
        h = np.eye(3)
        h[2] = (m-(m-t*e)/k)/t
        h[0] = [.4, 0., 40.]
        h[1] = [0., .4, 32.]
        x = edge.first.xy
        q = np.c_[x, np.ones(len(x))]@h.T
        pair = Link(1, 2, Plane(m, x), Plane(np.linalg.solve(h.T, m), q[:, :2]/q[:, 2:]), h)
        for bias in (0., t):
            self.assertLess(evaluate([pair], bias)["rms_px"], 1.e-10)
        self.assertEqual(audit([pair])["reason"], "multiple_minima")

    def test_constant_offset_and_no_geometric_cue(self):
        # Shifting BOTH planes' observed intercepts by a common amount must
        # shift the inferred bias, even with the fixed zero-bias weights.
        link = example(.11)
        offset = np.array([0., 0., .12])
        updated = replace(link, first=replace(link.first, coeff=link.first.coeff+offset),
                          second=replace(link.second, coeff=link.second.coeff+offset))
        row = audit([updated])
        self.assertTrue(row["ok"], row)
        self.assertAlmostEqual(row["bias_px"], .23, places=10)
        stationary = Link(0, 1, link.first, link.first, np.eye(3))
        self.assertEqual(audit([stationary])["reason"], "rank")

    def test_zero_is_not_a_forced_fallback_on_conflicts(self):
        first = example(-.55)
        second = replace(example(.55, tilt=-.0028), i=2, j=3)
        row = audit([first, second])
        self.assertEqual(row["reason"], "inconsistent_transfer", row)
        self.assertIsNone(row["bias_px"])

    def test_uncertainty_uses_source_samples_and_reused_visits(self):
        edge = example(.18)
        other = replace(example(.18, ratio=.62), i=0, j=2)
        # Independent second acquisition versus the same FIRST camera image
        # reused in two links. The latter must not gain independent precision.
        shared = audit([edge, other])
        separate = audit([edge, replace(other, i=3)])
        self.assertGreater(shared["sigma_px"], separate["sigma_px"])
        original = audit([edge])
        high = audit([edge], noise_px=1.)
        self.assertAlmostEqual(high["sigma_px"], 4.*original["sigma_px"])
        self.assertEqual(high["reason"], "insufficient_precision")

    def test_absent_invalid_and_mirrored(self):
        self.assertEqual(audit([])["reason"], "no_links")
        edge = example(.1, step=20)
        for invalid in (replace(edge, H=np.full((3, 3), np.nan)),
                        replace(edge, H=np.diag([-1., 1., 1.])),
                        replace(edge, j=0)):
            row = audit([invalid])
            self.assertFalse(row["ok"])
            self.assertIsNone(row["bias_px"])


if __name__ == "__main__":
    run = unittest.main(exit=False)
    if os.name == "nt":
        values = (ct.c_ulonglong*9)()
        values[0] = ct.sizeof(values)
        if not kernel.K32GetProcessMemoryInfo(handle, values, ct.sizeof(values)):
            raise ct.WinError()
        peak = max(values[1], values[8])/2**20
        print(f"Peak {peak:.2f} MiB")
        if peak >= 140.:
            raise MemoryError("memory_budget")
    raise SystemExit(0 if run.result.wasSuccessful() else 1)
