"""Compare integer locations, exact Q6 predictions and cell assignments."""
from synthetic import CAM, model, np, room
from statistics import median
from time import perf_counter
import sys
from unittest import TestCase, main

from geometry_v11.v20.fast_seal.rows import support
from geometry_v11.v20.fast_seal.bands import Sites
from geometry_v11.v20 import hd_probe, wire
from geometry_v11.quality import solid_evidence
from geometry_v11.v20.upright import window


def equal(oracle, result):
    expected, counts = oracle
    actual, other = result
    if counts != other or len(expected.faces) != len(actual.faces):
        raise AssertionError((counts, other))
    if (expected.shape, expected.delta, expected.method) != (actual.shape, actual.delta, actual.method):
        raise AssertionError("probe_changed")
    for a, b in zip(expected.faces, actual.faces, strict=True):
        if a.axis != b.axis:
            raise AssertionError("face_changed")
        for key in ("x", "y", "cells", "expected"):
            x, y = getattr(a, key), getattr(b, key)
            if x.dtype != y.dtype or x.shape != y.shape or x.tobytes() != y.tobytes():
                raise AssertionError((a.axis, key, np.flatnonzero(x != y)[:10],
                                      np.max(abs(x-y))))


class Rows(TestCase):
    def test_varied_poses(self):
        rng = np.random.default_rng(7490)
        stats = {}
        for i in range(40):
            box = model(rng.uniform(-1.4, 1.4), rng.uniform(-.4, .4), rng.uniform(-.3, .3),
                        rng.uniform([-120., -80., 1350.], [120., 80., 3200.]),
                        rng.uniform([75., 170., 80.], [280., 360., 210.]))
            equal(window.support(box, CAM), support(box, CAM, stats=stats))
        self.assertGreater(stats.get("rows", 0), 35)
        print("poses", stats)

    def test_grazing_edges_and_ties(self):
        stats = {}
        for angle in (0., 1.e-10, .02, .55, 1.57):
            box = model(angle, 0., 0., (0., 0., 2040.), (240., 320., 240.))
            cam = dict(CAM, fx=960., fy=960., d_cx=.5, baseline_mm=30.)
            equal(window.support(box, cam), support(box, cam, stats=stats))
        self.assertGreater(stats.get("dense", 0), 0)

    def test_clipped_and_missing(self):
        for box in ({}, model(center=(1200., 0., 1100.))):
            with self.assertRaises(ValueError) as oracle:
                window.support(box, CAM)
            with self.assertRaises(ValueError) as fast:
                support(box, CAM)
            self.assertEqual(str(fast.exception), str(oracle.exception))

    def test_limits_on_pixel_boundaries(self):
        for step in (-1.e-10, 0., 1.e-10):
            for tilt in (0., 1.e-13, -.035):
                cam = dict(CAM, fx=960., fy=960., d_cx=0., baseline_mm=32.)
                box = model(step, 0., tilt, (step, 0., 2040.), (240., 320., 240.))
                equal(window.support(box, cam), support(box, cam))


class Borders(TestCase):
    def test_even_split_strict_majority_sentinels_and_confidence(self):
        box = model()
        sparse = hd_probe.prepare_q6(CAM, box)
        full, _ = window.support(box, CAM)
        sites = Sites(box, CAM, sparse, full)
        self.assertEqual(len(sites.bands), 2)
        q = np.zeros(hd_probe.HD, np.uint16)
        flags = np.full(q.shape, 2, np.uint8)
        rng = np.random.default_rng(83)
        for k in range(13):
            flags.fill(2)
            q.fill(6100)
            if k < 9:
                for band in sites.bands:
                    hit = np.arange(16) % 8 < k
                    q[band.y[:, ~hit], band.x[:, ~hit]] = 0
            elif k == 9:
                q.fill(65535)
            elif k == 10:
                q.fill(6144)
            elif k == 11:
                flags.fill(0x12)
            else:
                q[sites.at] = rng.integers(0, 6600, len(sites.at[0]), dtype=np.uint16)
                flags[sites.at] = rng.choice([0, 2, 16, 18, 128, 130, 144, 146],
                                             len(sites.at[0])).astype(np.uint8)
            dense = wire.reliable(q, flags)
            sparse_mask = sites.trust(q, flags)
            self.assertEqual(sparse(q, dense), sparse(q, sparse_mask))
            self.assertEqual(full(q, dense), full(q, sparse_mask))
            oracle = solid_evidence.ribbons(box["corners"], CAM, q, dense)
            expected = "object_continues" if all(r["continues"] for r in oracle) else None
            self.assertEqual(sites.border(q, sparse_mask), expected)
            for band, evidence in zip(sites.bands, oracle, strict=True):
                self.assertEqual(band.continues(q, sparse_mask), evidence["continues"])


def timing():
    for z in (1250., 1850., 2650.):
        box = model(center=(0., 0., z))
        times = [[], []]
        for trial in range(6):
            pair = [None, None]
            for i in (trial % 2, 1-trial % 2):
                call = (window.support, support)[i]
                start = perf_counter()
                pair[i] = call(box, CAM)
                times[i].append(1000.*(perf_counter()-start))
            equal(*pair)
        print(z, "mm", pair[0][1], "median ms", *(round(median(t), 3) for t in times))


if __name__ == "__main__":
    bench = "--timing" in sys.argv
    if bench:
        sys.argv.remove("--timing")
    result = main(exit=False).result
    if bench and result.wasSuccessful():
        room()
        timing()
    print("peak MiB", room())
    raise SystemExit(0 if result.wasSuccessful() else 1)
