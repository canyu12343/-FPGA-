"""Generated two-wall witness and visibility comparisons on one immutable slab."""
from pathlib import Path
import site
import sys
from time import perf_counter_ns

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent), str(HERE.parents[2]/"software/host_pc")]
from join_speed import guard

if __name__ == "__main__":
    guard.reserve()
if site.getusersitepackages() not in sys.path:
    sys.path.append(site.getusersitepackages())

import cv2
import numpy as np
from udp_contest_v9 import DTYPE
from geometry_v11 import field_corner, field_solve
from geometry_v11.quality import occlusion, visibility
from geometry_v11.v19 import burst_fast, flank_fast
from rim_batch.test_batch import scene
from join_speed.depths import Depths
from join_speed.test_join import exact, observed


def fixture(case):
    chart, _, (q, ok, left, right) = scene()
    buf = np.zeros((8, 480, 640), DTYPE)
    for i, f in enumerate(buf):
        f["left"] = f["raw_left"] = left
        f["right"] = f["raw_right"] = right
        f["raw_left"][0, 0] = 9+i
        f["raw_right"][0, 0] = 241-i
        f["disp_q"] = np.where(ok, q+(i % 2), 0)
        f["conf"] = (ok*194).astype("u1")
        if case == "closer":
            f["disp_q"][250:340, 376:384] = 46*64
            f["left"][250:340, 376:384] = 45
            f["right"][250:340, 330:338] = 45
        elif case == "conflict" and i >= 4:
            f["disp_q"][ok] += 96
        elif case == "weak":
            f["conf"][::3, 1::2] = 2
            f["conf"][::5, ::2] = 0
    buf.flags.writeable = False
    boxes = [chart.box(field_corner.Profile(-110.+d, d, 110.+d, 38., np.pi/4.), 232.)
             for d in (0., .875)]
    return tuple(buf), chart.cam, boxes


def pair(raw, cam, boxes, variant, read):
    t0, c0 = perf_counter_ns(), read()
    fn = field_solve.witness if variant == "old" else burst_fast.witness
    votes = observed(lambda: fn(boxes[0]["corners"], raw, cam))
    t1, c1 = perf_counter_ns(), read()
    def both(sample):
        return [observed(lambda: visibility.check(raw, cam, item, depth_sampler=sample)) for item in boxes]
    work = None
    if variant == "shared":
        with Depths(raw) as depths:
            audits = both(depths)
            work = depths.requested, depths.calculated
    else:
        audits = both(None if variant == "old" else flank_fast.depths)
    t2, c2 = perf_counter_ns(), read()
    return (votes, audits), np.array([[t1-t0, t2-t1, t2-t0], [c1-c0, c2-c1, c2-c0]])/1.e6, work


def main():
    guard.check()
    if burst_fast.connect() is None:
        raise RuntimeError("requires_registered_burst_fast")
    read = guard.clock()
    for case in ("clean", "closer", "conflict", "weak"):
        guard.check()
        raw, cam, boxes = fixture(case)
        samples = {k: [] for k in ("old", "packed", "shared")}
        expected = None
        for i in range(3 if case == "clean" else 1):
            for offset in range(3):
                guard.check()
                k = list(samples)[(i+offset) % 3]
                result, cost, work = pair(raw, cam, boxes, k, read)
                if expected is None:
                    expected = result
                exact(expected, result)
                samples[k].append(cost)
                if work is not None:
                    requested, calculated = work
        print(case, "witness", expected[0][0], "visibility",
              [s if s == "ok" else reason for s, reason in expected[1]],
              "requested/calculated", requested, calculated)
        if not 0 < calculated < requested:
            raise AssertionError("empty overlap")
        if case == "clean":
            if expected[0][0] != "ok" or any(s != "ok" for s, _ in expected[1]):
                raise AssertionError("clean fixture rejected")
            print("witness / both visibility / total")
            for k, costs in samples.items():
                ms, cycles = np.median(np.stack(costs), axis=0)
                print(k, "ms", ms.round(3).tolist(), "Mcycles", cycles.round(3).tolist())
        elif case == "closer" and expected[1][0][1] != "occluding_layer":
            raise AssertionError("missing occluder veto")
        elif case == "conflict" and expected[0][0] == "ok":
            raise AssertionError("missing half-window veto")
        if case == "weak":
            x = np.arange(160, 490, dtype=np.intp).repeat(3)
            y = np.full_like(x, 265)
            with Depths(raw) as depths:
                for order in (slice(None), slice(None, None, -1)):
                    args = raw, x[order], y[order]
                    exact(occlusion.depths(*args), depths(*args))
                try:
                    depths(raw[::-1], x, y)
                except RuntimeError:
                    pass
                else:
                    raise AssertionError("reordered owner accepted")
            try:
                depths(raw, x, y)
            except RuntimeError:
                pass
            else:
                raise AssertionError("reused expired observations")
        del raw
    print(guard.check())


if __name__ == "__main__":
    cv2.setNumThreads(1)
    main()
