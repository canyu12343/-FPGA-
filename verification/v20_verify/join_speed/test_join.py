"""One-core generated differential exercise. No file or device inputs."""
from pathlib import Path
import site
import sys
from time import perf_counter_ns
import unittest

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent), str(HERE.parents[2]/"software/host_pc")]
from join_speed import guard

if __name__ == "__main__":
    guard.reserve()
if site.getusersitepackages() not in sys.path:
    sys.path.append(site.getusersitepackages())

import cv2
import numpy as np

from geometry_v11 import measure
from geometry_v11.joint import current
from geometry_v11.v19 import acquire
from geometry_v11.v19.lock import Lock
from geometry_v11.v19.work_cut import Retired, uninterrupted
from geometry_v11.v20.reentry import repeatable

from join_speed import geometry, install, scenes

TIMING = False
KINDS = ("texture", "dense", "fallback", "isolated")


def check():
    if __name__ == "__main__":
        return guard.check()


def exact(a, b, path=""):
    if type(a) is not type(b):
        raise AssertionError((path, type(a), type(b)))
    if isinstance(a, dict):
        if list(a) != list(b):
            raise AssertionError((path, list(a), list(b)))
        for key in a:
            exact(a[key], b[key], path+"."+key)
    elif isinstance(a, (tuple, list)):
        if len(a) != len(b):
            raise AssertionError((path, len(a), len(b)))
        for i, (x, y) in enumerate(zip(a, b)):
            exact(x, y, path+"."+str(i))
    elif isinstance(a, (np.ndarray, np.generic, float)):
        x, y = np.asarray(a), np.asarray(b)
        if x.dtype != y.dtype or x.shape != y.shape or x.tobytes() != y.tobytes():
            raise AssertionError((path, x.dtype, y.dtype, x.shape, y.shape))
    elif hasattr(a, "__dict__"):
        if set(vars(a)) != set(vars(b)):
            raise AssertionError((path, set(vars(a)) ^ set(vars(b))))
        for key in vars(a):
            exact(getattr(a, key), getattr(b, key), path+"."+key)
    elif a != b:
        raise AssertionError((path, a, b))


def make_initial(sample, engine):
    chart, ev, proposal = sample[:3]
    trace = dict(source="measured_floor", floor_observed=True, refinement="refine", local_certified=True)
    return acquire.Initial(chart, ev, proposal, engine, trace)


def exercise(sample, kind, *, checkpoint=uninterrupted, mark=None):
    chart, ev, proposal = sample[:3]
    plan = None
    try:
        if kind == "old":
            base = current.Refit(chart, ev.eyes, *ev.observed, proposal)
        else:
            plan = install.Prepared(chart, ev, proposal, bounded=kind == "bounded")
            base = plan.engine
        initial = make_initial(sample, base)
        if mark:
            mark("base")
        checkpoint("reviewed")
        engine = repeatable.prospective(initial) if plan is None else plan.consume(initial)
        initial.trace["paired_probes"] = engine is not base
        if mark:
            mark("selection")
        lock = Lock(engine, ev.eyes, differential=True, stable=ev.observed[1])
        if mark:
            mark("lock")
        return base, lock, initial.trace
    finally:
        if plan is not None:
            plan.retire()


def observed(fn):
    try:
        return "ok", fn()
    except measure.NUMERIC as exc:
        return type(exc).__name__, str(exc)


def challenge(lock, sample):
    ev, held, confidence = sample[1], sample[3], sample[4]
    fixtures = ((ev.eyes, held, confidence),
                (ev.eyes, held, np.zeros_like(confidence)),
                ((255-ev.eyes[0], ev.eyes[1]), held, confidence),
                (ev.eyes, held+np.uint16(80), confidence))
    return [observed(lambda: lock.update(eyes, q, c)) for eyes, q, c in fixtures]


class Joined(unittest.TestCase):
    def setUp(self):
        check()

    def test_install_and_challenge(self):
        for name in KINDS:
            with self.subTest(name=name):
                check()
                sample = scenes.sample(name)
                log = []
                old = exercise(sample, "old", checkpoint=log.append)
                base, lock, trace = old
                self.assertEqual(log, ["reviewed"])
                expected = challenge(lock, sample)
                print(name, "support", base.patch.supported, [len(a) for a in base.patch.by_face],
                      "texture", trace.get("texture_probes"), "isolated", trace.get("isolated_probes"),
                      "challenges", [s if s == "ok" else info for s, info in expected], flush=True)
                self.assertEqual(expected[0][0], "ok")
                self.assertTrue(all(item[0] != "ok" for item in expected[1:]))
                self.assertEqual(trace["paired_probes"], name != "fallback")
                self.assertEqual(trace.get("isolated_probes", False), name == "isolated")
                for path in ("shared", "bounded"):
                    check()
                    stages = []
                    fresh = exercise(sample, path, checkpoint=stages.append)
                    exact(log, stages)
                    exact(old, fresh)
                    exact(expected, challenge(fresh[1], sample))

    def test_random_mask_order(self):
        chart, ev, box, _, _ = scenes.sample("isolated")
        family = geometry.Geometry(chart, ev.eyes, *ev.observed, box)
        rng = np.random.default_rng(913)
        for rate in (0., .11, .39, .78, 1.):
            check()
            keep = ev.observed[1] & (rng.random((480, 640), dtype=np.float32) < rate)
            old = observed(lambda: current.Refit(chart, ev.eyes, ev.observed[0], keep, box))
            new = observed(lambda: family.variant(keep))
            exact(old, new)
        with self.assertRaisesRegex(RuntimeError, "mask_expansion"):
            family.variant(np.ones_like(keep))

    def test_source_and_retirement(self):
        sample = scenes.sample("texture")
        chart, ev, box = sample[:3]
        for change in ("crc", "proposal", "evidence", "zones", "certified"):
            check()
            prepared = install.Prepared(chart, ev, box)
            initial = make_initial(sample, prepared.engine)
            if change == "crc":
                ev.med[1, 10, 11] ^= 1
            elif change == "proposal":
                initial.proposal = dict(box)
            elif change == "evidence":
                initial.evidence = type(ev)(**vars(ev))
            elif change == "zones":
                initial.zones = object()
            else:
                initial.trace["local_certified"] = False
            with self.assertRaisesRegex((ValueError, RuntimeError), "owner_changed|uncertified_tracking"):
                prepared.consume(initial)
            if change == "crc":
                ev.med[1, 10, 11] ^= 1
            with self.assertRaisesRegex(RuntimeError, "already_retired"):
                prepared.consume(initial)

        def retire(place):
            raise Retired(place)

        for path in ("old", "shared", "bounded"):
            with self.assertRaisesRegex(Retired, "reviewed"):
                exercise(sample, path, checkpoint=retire)

    def test_cost(self):
        if not TIMING:
            return
        read = guard.clock()
        for name in ("texture", "isolated", "dense"):
            check()
            sample = scenes.sample(name)
            results = {kind: [] for kind in ("old", "shared", "bounded")}
            reference = None
            for order in ((0, 1, 2), (1, 2, 0), (2, 0, 1)):
                for idx in order:
                    check()
                    path = list(results)[idx]
                    points = {}
                    def mark(tag):
                        points[tag] = perf_counter_ns(), read()
                    mark("start")
                    result = exercise(sample, path, mark=mark)
                    if reference is None:
                        reference = result
                    else:
                        exact(reference, result)
                    stamps = np.array(list(points.values()), dtype=np.int64)
                    elapsed = np.vstack((np.diff(stamps, axis=0), stamps[-1]-stamps[0]))
                    results[path].append(elapsed/1.e6)
            print(name, "base / selection / lock / total")
            for path, values in results.items():
                mid = np.median(np.stack(values), axis=0)
                print(path, "ms", np.round(mid[:, 0], 3).tolist(),
                      "Mcycles", np.round(mid[:, 1], 3).tolist(), flush=True)


if __name__ == "__main__":
    cv2.setNumThreads(1)
    if "--timing" in sys.argv:
        sys.argv.remove("--timing")
        TIMING = True
    check()
    suite = unittest.main(exit=False, failfast=True)
    print("numpy", np.__version__, "opencv", cv2.__version__, check())
    sys.exit(not suite.result.wasSuccessful())
