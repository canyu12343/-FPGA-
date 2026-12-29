"""Run with python -B verification/v20_verify/nomination_cost/test_scoped.py."""
import os
from pathlib import Path
import sys
from time import perf_counter
from types import SimpleNamespace
import unittest


if __name__ == "__main__":
    for name in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "NUMEXPR_NUM_THREADS"):
        os.environ[name] = "1"
    if os.name == "nt":
        import ctypes as ct
        kernel = ct.windll.kernel32
        kernel.GetCurrentProcess.restype = ct.c_void_p
        proc = ct.c_void_p(kernel.GetCurrentProcess())
        mask, system = ct.c_size_t(), ct.c_size_t()
        if not kernel.GetProcessAffinityMask(proc, ct.byref(mask), ct.byref(system)):
            raise ct.WinError()
        if not kernel.SetProcessAffinityMask(proc, ct.c_size_t(mask.value & -mask.value)):
            raise ct.WinError()
        kernel.SetPriorityClass(proc, 0x40)

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[2] / "software/host_pc"))
sys.path.insert(0, str(HERE))
import cv2
import numpy as np

if __name__ == "__main__":
    cv2.setNumThreads(1)

from geometry_v11 import field_corner
from geometry_v11.field_lab import silhouette
from geometry_v11.joint import facets, uprights
from geometry_v11.v19 import cold_groups, cold_sides, track_seed
from geometry_v11.v19.work_cut import Retired
from geometry_v11.v20.reentry import fast_rim
from scoped import Search


def binary(value):
    if isinstance(value, (uprights.Mode, field_corner.Profile)):
        return type(value), binary(vars(value))
    if isinstance(value, dict):
        return tuple((k, binary(v)) for k, v in value.items())
    if isinstance(value, (list, tuple)):
        return type(value), tuple(map(binary, value))
    if isinstance(value, (np.ndarray, np.generic, float)):
        a = np.asarray(value)
        return type(value), a.shape, a.dtype.str, a.tobytes()
    return value


def columns(n=106, width=78., f=420., rng=None):
    x = np.resize(np.arange(-width, width+1, 3.), n)
    p = field_corner.Profile(-width-3., 0., width+3., 14., np.pi/4)
    if rng is not None:
        rng.shuffle(x)
    d = p.at(x, f)
    votes = np.full(n, 80., "f")
    h = np.full(n, 75.)
    if rng is not None:
        d += rng.normal(0., .20, n)
        votes = rng.integers(8, 96, n).astype(rng.choice(["f", "d"]))
        h += rng.normal(0., 3., n)
    return uprights.Columns(x, d*40./18., d, votes, h)


def fan(xs):
    return [(float(x), .8) for x in xs]


ORDINARY = fan([-120, -103, -85, -73, -64, -28, 0, 27, 60, 81, 99, 109])
RIM = fan([-93, -90, -81, -67, -44, -28, 0, 27, 54, 83, 91, 103])


class PortableChart(field_corner.Chart):
    """Small optical test only, no native extension loading or compilation."""
    def cold_rims(self, profile, x):
        return tuple(silhouette.depth(self, profile, x, rear) for rear in (True, False))

    def cold_delta(self, eyes, x, y, d, offset):
        for i, image in enumerate(eyes):
            a, first = self.sample(image, x, y+offset, d, i)
            b, second = self.sample(image, x, y-offset, d, i)
            yield (a-b)*first*second

    def cold_columns(self, eyes, x, y, d, scale):
        rows = []
        for i, image in enumerate(eyes):
            value, valid = self.sample(image, x, y, d, i)
            delta = value[:, 4:]-value[:, :-4]
            sign = np.sign(np.median(delta, axis=0))
            g = np.clip(delta*sign/scale, 0., 1.)*(valid[:, 4:] & valid[:, :-4])
            rows.append((sign, g.mean(0), np.median(g, axis=0)))
        return tuple(np.asarray(item) for item in zip(*rows))


def optical_fixture(texture=False):
    cam = dict(fx=190., fy=190., cx=80., cy=64., d_cx=0., baseline_mm=18., width=160, height=128)
    chart = PortableChart(([0., -1., 0.], 40.), cam)
    pr = field_corner.Profile(-42., 0., 42., 11.5, np.pi/4)
    x = np.arange(-39., 40., 3.)
    d = pr.at(x, chart.F)
    cols = uprights.Columns(x, d*chart.h/chart.B, d, np.full(x.shape, 80., "f"), np.full(x.shape, 75.))
    box = chart.box(pr, 75.)
    eyes = []
    for eye, key in enumerate(("left", "right")):
        img = np.full((128, 160), 10, "u1")
        xy = np.rint(box[key]).astype("i")
        cv2.fillConvexPoly(img, xy[[0, 1, 3, 2]], 98)
        cv2.fillConvexPoly(img, xy[[0, 1, 5, 4]], 203)
        if texture:
            # Rectified synthetic background stripes give the ordinary and
            # wider search repeated support sets without extra depth samples.
            for offset in (-60, -54, -49, 49, 54, 60):
                col = round(cam["cx"]+offset-eye*float(d[0]))
                img[img[:, col] == 10, col] = 17
        img.flags.writeable = False
        eyes.append(img)
    return chart, tuple(eyes), cols


def sweep(provider, chart, cols, fans):
    return [[provider.triples(chart, cols, mode, peaks) for mode in provider.modes(cols)]
            for peaks in fans]


class Equivalence(unittest.TestCase):
    def test_scored_rows_and_cut_positions(self):
        # Duplicate unsorted columns, exact cutoff equality and both signed zeros.
        x = np.array([-3., 6., 4., -3., -18., 0., -9., 18., 21., -33., -27., 30.])
        xl = np.array([-36., -36., -35., -34., -12., -41., -41., -41., -41.])
        xm = np.array([-0., +0., +0., +0., 4., 6., 6., -27., 18.])
        xr = np.array([26., 26., 26., 26., 18., 20., 21., 21., 31.])
        args = SimpleNamespace(F=420.), x, 14.-np.abs(x)*.025, np.ones_like(x), xl, xm, xr
        old = cold_groups._fit_groups(*args)
        scope = Search()
        for _ in range(2):
            new = scope._fit_groups(*args)
            for i, (a, b, c) in enumerate(zip(xl, xm, xr)):
                if min(sum((x > a+2.) & (x <= b)), sum((x > b) & (x < c-2.))) < 2:
                    self.assertTrue(np.all(np.minimum(old[0][i], old[1][i]) < 1.15))
                    self.assertTrue(np.all(np.minimum(new[0][i], new[1][i]) < 1.15))
                else:
                    self.assertEqual(binary([z[i] for z in old]), binary([z[i] for z in new]))
        for key in ("zero_score", "shared", "cross_pass"):
            self.assertGreater(scope.work[key], 0)

    def test_every_returned_bit_including_ties_and_changed_evidence(self):
        rng = np.random.default_rng(8729)
        chart = SimpleNamespace(F=420.)
        nonempty = 0
        for n in (19, 27, 35, 45, 56, 64, 79, 91, 106, 161, 205, 384):
            for jitter in (None, rng):
                c = columns(n=n, rng=jitter)
                peaks = [(float(x), float(y)) for x, y in
                         zip(rng.choice(np.arange(-114, 115, .5), 12, replace=False),
                             rng.choice([.06, .21, .7, .95], 12))]
                modes = cold_groups.modes(c)
                scope = Search()
                self.assertEqual(binary(scope.modes(c)), binary(modes))
                for mode in modes:
                    for p in (ORDINARY, RIM, peaks, RIM[:4], list(reversed(ORDINARY))):
                        # All ranked rows, not just the first 16 or the winner.
                        old = cold_groups.triples(chart, c, mode, p, 220)
                        new = scope.triples(chart, c, mode, p, 220)
                        self.assertEqual(binary(new), binary(old))
                        nonempty += bool(old)
                if modes:
                    c.disparity[0] = np.nextafter(c.disparity[0], np.inf)
                    self.assertEqual(binary(scope.modes(c)), binary(cold_groups.modes(c)))
                    self.assertEqual(scope.work["vote_passes"], 2)
                    self.assertEqual(binary(scope.triples(chart, c, modes[0], RIM)),
                                     binary(cold_groups.triples(chart, c, modes[0], RIM)))
        self.assertGreater(nonempty, 50)

    def test_optical_candidates_in_both_production_passes(self):
        chart, eyes, cols = optical_fixture()
        for image in (eyes, (eyes[0], np.zeros_like(eyes[1]))):
            steps, new_steps = [], []
            baseline = cold_sides.Grouped.hypotheses(chart, image, cols)
            baseline.extend(fast_rim.candidates(chart, image, cols, checkpoint=steps.append))
            scope = Search()
            actual = scope.hypotheses(chart, image, cols)
            actual.extend(scope.extra(chart, image, cols, checkpoint=new_steps.append))
            self.assertEqual(binary(actual), binary(baseline))
            self.assertEqual(steps, new_steps)
            self.assertEqual(bool(actual), image is eyes)
            self.assertEqual((scope.work["vote_passes"], scope.work["vote_reuse"]), (1, 1))
        def stop(stage):
            raise Retired(stage)
        with self.assertRaises(Retired):
            list(Search().extra(chart, eyes, cols, checkpoint=stop))

    def test_dense_first_pass_then_changed_brightness(self):
        c = columns(n=53)
        chart = SimpleNamespace(F=420.)
        scope = Search()
        mode = scope.modes(c)[0]
        first = fan(range(-75, 76, 14))
        second = [(x, .65 if x < 0 else .35) for x, _ in reversed(first)]
        a = scope.triples(chart, c, mode, first)
        self.assertEqual(scope.work["direct_fans"], 1)
        before = scope.work["computed"]
        b = scope.triples(chart, c, mode, second)
        self.assertEqual(scope.work["computed"], before)
        self.assertGreater(scope.work["cross_pass"], 0)
        self.assertNotEqual(binary(a), binary(b))
        for result, peaks in ((a, first), (b, second)):
            self.assertEqual(binary(result), binary(cold_groups.triples(chart, c, mode, peaks)))

    def test_side_fits_and_witnesses(self):
        chart, eyes, cols = optical_fixture(texture=True)
        profile = field_corner.Profile(-42., 0., 42., 11.5, np.pi/4)
        q = np.tile(np.rint(profile.at(np.arange(160)-80., chart.F)*64.).astype("u2"), (128, 1))
        ev = SimpleNamespace(eyes=eyes, observed=(q, np.ones(q.shape, bool)))
        def run(scope, frames):
            history, checkpoints = [], []
            provider = cold_sides.Grouped if scope is None else scope
            extra = fast_rim.candidates if scope is None else scope.extra
            probes = SimpleNamespace(accumulate=lambda *args: cols, hypotheses=provider.hypotheses)
            def partition(hits):
                history.extend(hits)
                return hits
            try:
                outcome = track_seed.pairs(chart, ev, frames, probes=probes, checkpoint=checkpoints.append,
                                           partition=partition, extra=extra)
            except ValueError as exc:
                outcome = str(exc)
            return outcome, checkpoints, history
        frames = [dict(disp_q=q, conf=np.full(q.shape, 194, "u1")) for _ in range(8)]
        old = run(None, frames)
        scoped = Search()
        new = run(scoped, frames)
        self.assertEqual(binary(new), binary(old))
        self.assertGreater(scoped.work["shared"], 0, scoped.work)
        self.assertTrue(new[2], "synthetic wall fit missing")
        self.assertIsInstance(new[0], tuple)
        winner, proof = new[0]
        self.assertEqual(set(proof["observations"]), {"left", "right"})
        # A different solid with an equally high score must still veto.
        other = dict(winner, dims=np.asarray(winner["dims"])*1.2)
        with self.assertRaisesRegex(ValueError, "competing_solids"):
            facets.choose([new[0], (other, proof)])
        # No repeated Q6 evidence in the second half, even with identical
        # nomination inputs and unchanged optical candidates.
        for f in frames[4:]:
            f["conf"].fill(0)
        before = run(None, frames)
        after = run(Search(), frames)
        self.assertEqual(binary(after), binary(before))
        self.assertEqual(after[0], "no_complete_pair")

    def test_synthetic_work(self):
        chart = SimpleNamespace(F=420.)
        for label, c, peaks in (
            ("overlap", columns(), (ORDINARY, RIM)),
            # A single layer of half-bin-centred columns, matching the
            # measured-floor accumulator lattice and the two peak windows.
            ("single-layer", columns(n=52, width=76.5),
             (fan([-112, -96, -79, -52, -33, -18, 0, 26, 49, 79, 97, 113]),
              fan([-92, -85, -79, -47, -33, -16, 0, 26, 48, 79, 85, 92]))),
            ("distinct", columns(n=53), (fan(range(-75, 76, 14)), fan(range(-72, 74, 14)))),
        ):
            expected = sweep(cold_groups, chart, c, peaks)
            times = [[], []]
            for i in range(6):
                scope = Search()
                for j in (i % 2, 1-i % 2):
                    version = (cold_groups, scope)[j]
                    before = perf_counter()
                    result = sweep(version, chart, c, peaks)
                    times[j].append((perf_counter()-before)*1000)
                    self.assertEqual(binary(result), binary(expected))
            w = scope.work
            self.assertEqual(w["requested"], w["computed"]+w["shared"]+w["zero_score"])
            if label == "distinct":
                self.assertEqual(w["direct_fans"], 2)
            else:
                self.assertGreater(w["shared"], 0)
                self.assertGreater(w["cross_pass"], 0)
                self.assertTrue(any(rows for lane in expected for rows in lane))
            print(label, "two-pass median ms", np.median(times, axis=1).round(3).tolist(), dict(w))


if __name__ == "__main__":
    unittest.main()
