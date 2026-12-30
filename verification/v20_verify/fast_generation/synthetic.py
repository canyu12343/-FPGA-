"""Standalone synthetic check with preinstalled binaries only."""
from pathlib import Path
import sys


def main():
    if sys.argv[1:] not in ([], ["--timing"]):
        raise SystemExit("usage: synthetic.py [--timing]")
    here = Path(__file__).resolve().parent
    sys.path[:0] = [str(here.parent), str(here.parents[2]/"software/host_pc")]
    from rim_accelerate import budget
    budget.reserve()

    from rim_batch.test_batch import scene
    from geometry_v11.optics import native
    from geometry_v11.v20.reentry import cold_math, rim_native
    from fast_generation import compare, provider
    import cv2
    import numpy as np

    cv2.setNumThreads(1)
    runner = rim_native.load()
    candidate = provider.Grouped(runner, cold_math.load())
    print("checked", *runner.identity)
    for case in ("plain", "stripes", "tilt", "flat"):
        budget.check()
        chart, cols, planes = scene(case == "stripes")
        eyes = planes[2:]
        if case == "tilt":
            n = np.array([.017, -.999, -.031])
            chart = native.Chart((n/np.linalg.norm(n), 190.), dict(chart.cam, d_cx=.125))
        if case == "flat":
            eyes = tuple(np.zeros_like(a) for a in eyes)
        info = compare.compare(candidate, chart, eyes, cols,
                               repeats=4 if "--timing" in sys.argv else 0)
        if not info.get("modes") or info["refused"]:
            raise AssertionError(case + ": insufficient coverage")
        if case == "plain" and not info["selected"]:
            raise AssertionError("missing ordinary candidate")
        if case == "flat" and info["selected"]:
            raise AssertionError("blank stereo pair nominated a wall")
        print(case, info)
        del chart, cols, planes, eyes
    print("numpy", np.__version__, "opencv", cv2.__version__, budget.check())


if __name__ == "__main__":
    main()
