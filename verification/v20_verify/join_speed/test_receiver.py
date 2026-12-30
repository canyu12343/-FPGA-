"""One-core checked, generated E99 receiver tests. No process, device or file inputs."""
from contextlib import contextmanager
from copy import copy
import os
from pathlib import Path
import site
import sys
from time import perf_counter_ns
import unittest
import weakref

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent), str(HERE.parents[2]/"software/host_pc")]
from join_speed import guard

if __name__ == "__main__":
    guard.reserve()
if site.getusersitepackages() not in sys.path:
    sys.path.append(site.getusersitepackages())

import cv2
import numpy as np

from geometry_v11.joint import current
from geometry_v11.v19 import acquire
from geometry_v11.v19.work_cut import Retired
from geometry_v11.v20.reentry import cold_slot, repeatable, shared_refit
from geometry_v11.v20.reentry.shared_refit.variants import Variants
from join_speed import scenes
from join_speed.test_join import exact, observed

FLAG = "PG200_SHARED_REFIT"
TIMING = False


@contextmanager
def setting(flag):
    old = os.environ.pop(FLAG, None)
    try:
        if flag is not None:
            os.environ[FLAG] = flag
        yield
    finally:
        os.environ.pop(FLAG, None)
        if old is not None:
            os.environ[FLAG] = old


class Planes:
    """Supply six generated arrays at the Prepare.consume boundary."""
    light = None

    def __init__(self, ev):
        self.ev = ev

    def consume(self, raw, zones):
        if self.ev is None or raw != ():
            raise AssertionError("fixture reused")
        ev, self.ev = self.ev, None
        return ev


def restore(sample, *, excluded=None, certified=True):
    chart, ev, box = sample[:3]
    region = None if excluded is None else (2., .99, np.packbits(excluded))
    trace = dict(local_certified=certified, floor_observed=True, refinement="refine",
                 source="measured_floor", motion=0. if region is None else 2.,
                 floor=dict(normal=chart.n, height_mm=chart.h))
    return cold_slot._restore((), chart.cam, trace, (box, region), prepared=Planes(ev))


def install(sample, flag, read=None):
    if __name__ == "__main__":
        guard.check()
    with setting(flag):
        if read:
            t, c = perf_counter_ns(), read()
        initial = restore(sample)
        initial.trace["method"] = initial.proposal["method"]
        result = acquire.Confirm(initial, None, None)
        if read:
            elapsed = np.array([perf_counter_ns()-t, read()-c])/1.e6
        else:
            elapsed = None
        trace = dict(initial.trace)
        report = trace.pop("shared_refit", None), trace.pop("shared_refit_attempts", None)
        if flag != "1" and (report != (None, None) or hasattr(initial, "_shared_refit")):
            raise AssertionError("default route changed")
        if flag == "1" and initial._shared_refit is not None:
            raise AssertionError("ticket leaked")
        return (initial.engine, result, trace), report, elapsed


def challenges(confirm, sample, *, occlusion=False):
    ev, held, conf = sample[1], sample[3], sample[4]
    tests = ((*ev.eyes, held, conf), (*ev.eyes, held, np.zeros_like(conf)),
             (255-ev.eyes[0], ev.eyes[1], held, conf), (*ev.eyes, held+np.uint16(80), conf))
    if occlusion:
        # Independent 7x7 changes, strictly inside the measured left silhouette.
        _, left, top, _, inside = confirm.lock.change.bank[0]
        mask = (inside & confirm.lock.change.stable).astype("u1")
        y, x = np.nonzero(cv2.erode(mask, np.ones((11, 11), "u1")))
        i = len(x)//3
        u, v = left+x[i], top+y[i]
        region = np.s_[v-3:v+4, u-3:u+4]
        altered, closer = ev.eyes[0].copy(), held.copy()
        altered[region] = np.where(altered[region] > 127, 0, 255)
        closer[region] = 6143
        tests += ((altered, ev.eyes[1], held, conf), (*ev.eyes, closer, conf))
    return [observed(lambda: confirm.challenge(data, None)) for data in tests]


class Receiver(unittest.TestCase):
    def setUp(self):
        self.check()

    def check(self):
        if __name__ == "__main__":
            guard.check()

    def test_default_and_shared(self):
        for kind, attempts in (("texture", 1), ("isolated", 3), ("fallback", 0), ("dense", 1)):
            with self.subTest(kind=kind):
                self.check()
                sample = scenes.sample(kind)
                old, _, _ = install(sample, None)
                off, _, _ = install(sample, "0")
                new, report, _ = install(sample, "1")
                self.assertEqual(report, ("selected" if attempts else "retained", attempts))
                exact(old, off)
                exact(old, new)
                results = challenges(old[1], sample, occlusion=kind == "dense")
                self.check()
                exact(results, challenges(new[1], sample, occlusion=kind == "dense"))
                self.assertEqual(results[0][0], "ok")
                self.assertTrue(all(code != "ok" for code, _ in results[1:]))
                print(kind, report, [r if r == "ok" else reason for r, reason in results], flush=True)

    def test_binding_and_failure(self):
        with setting("invalid"), self.assertRaisesRegex(RuntimeError, "PG200_SHARED_REFIT"):
            shared_refit.requested()
        sample = scenes.sample("texture")
        with setting("1"):
            with self.assertRaisesRegex(ValueError, "missing_discovery_receipt"):
                restore(sample, certified=False)
            for kind in ("q", "eye", "jac", "zones", "proposal", "trace", "certification"):
                self.check()
                sample = scenes.sample("texture")
                excluded = np.zeros((480, 640), bool) if kind == "zones" else None
                item = restore(sample, excluded=excluded)
                if kind == "q":
                    item.evidence.med[1, 11, 19] ^= 1
                elif kind == "eye":
                    item.evidence.eyes[1][8, 0] ^= 1
                elif kind == "jac":
                    item.engine.jac[0, 0] += .01
                elif kind == "zones":
                    item.zones.excluded[0, 0] = True
                elif kind == "proposal":
                    item.proposal = dict(item.proposal)
                elif kind == "trace":
                    item.trace = dict(item.trace)
                else:
                    item.trace["local_certified"] = False
                with self.assertRaisesRegex((ValueError, RuntimeError), "source_changed|uncertified"):
                    repeatable.prospective(item)
                self.assertEqual(item.trace["shared_refit"], "aborted")
                with self.assertRaisesRegex(RuntimeError, "spent"):
                    repeatable.prospective(item)

    def test_withdrawal_and_owner(self):
        sample = scenes.sample("texture")
        with setting("1"):
            # A withdrawal at 'reviewed' drops the Initial before Confirm.
            item = restore(sample)
            token = weakref.ref(item)
            del item
            self.assertIsNone(token())
            item = restore(sample)
            with self.assertRaisesRegex(RuntimeError, "wrong_owner"):
                repeatable.prospective(copy(item))
            with self.assertRaisesRegex(RuntimeError, "already_bound"):
                shared_refit.arm(item)
            repeatable.prospective(item)
            with self.assertRaisesRegex(RuntimeError, "spent"):
                repeatable.prospective(item)

            def interrupt(initial, builder):
                builder(initial, initial.evidence.observed[1])
                raise Retired("test_interrupted")

            item = restore(sample)
            with self.assertRaisesRegex(Retired, "test_interrupted"):
                shared_refit.consume(item, interrupt)
            self.assertEqual(item.trace["shared_refit"], "aborted")
            with self.assertRaisesRegex(RuntimeError, "spent"):
                repeatable.prospective(item)
            with self.assertRaisesRegex(ValueError, "motion_at_object"):
                restore(sample, excluded=np.ones((480, 640), bool))

    def test_mask_trials(self):
        sample = scenes.sample("isolated")
        chart, ev, box = sample[:3]
        with setting(None):
            item = restore(sample)
        builder = Variants(item)
        rng = np.random.default_rng(19)
        for rate in (0., .11, .39, .78, 1.):
            self.check()
            keep = ev.observed[1] & (rng.random((480, 640), dtype=np.float32) < rate)
            old = observed(lambda: current.Refit(chart, ev.eyes, ev.observed[0], keep, box))
            new = observed(lambda: builder(item, keep))
            exact(old, new)
        with self.assertRaisesRegex(RuntimeError, "expanded"):
            builder(item, np.ones_like(keep))
        with self.assertRaisesRegex(RuntimeError, "other_anchor"):
            builder(copy(item), keep)

    def test_cost(self):
        if not TIMING:
            self.skipTest("supply --timing for local comparison")
        read = guard.clock()
        for kind in ("texture", "isolated", "dense", "fallback"):
            self.check()
            sample = scenes.sample(kind)
            records = {None: [], "1": []}
            for order in ((None, "1"), ("1", None), (None, "1")):
                earlier = None
                for flag in order:
                    result, _, elapsed = install(sample, flag, read)
                    records[flag].append(elapsed)
                    if earlier is not None:
                        exact(earlier, result)
                    earlier = result
            print(kind, "original/shared [ms, Mcycles]",
                  *(np.median(np.stack(values), axis=0).round(3).tolist()
                    for values in records.values()), flush=True)


if __name__ == "__main__":
    cv2.setNumThreads(1)
    if "--timing" in sys.argv:
        sys.argv.remove("--timing")
        TIMING = True
    guard.check()
    suite = unittest.main(exit=False, failfast=True)
    print("numpy", np.__version__, "opencv", cv2.__version__, guard.check())
    sys.exit(not suite.result.wasSuccessful())
