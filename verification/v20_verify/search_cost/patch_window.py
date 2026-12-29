"""Synthetic cost and equivalence probe for joint.current.Patches lines 102–108.

No station, files, model, or calibration. Time a single face through the native
coordinate enumeration, including the full-size polygon raster in both paths.
"""
import os
import site
from statistics import median
import sys
from time import perf_counter_ns

for key in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS",
            "OPENCV_FOR_THREADS_NUM"):
    os.environ[key] = "1"
os.environ["OPENCV_OPENCL_RUNTIME"] = "disabled"

import numpy as np
# Same import order as workstation_osv8_v9. Keep the system NumPy under -s.
sys.path.append(site.getusersitepackages())
import cv2

cv2.setNumThreads(1)
SHAPE = (480, 640)
BLOCK = 64


def raster(quad):
    patch = np.zeros(SHAPE, "u1")
    cv2.fillConvexPoly(patch, np.rint(quad*32.).astype("i"), 1, shift=5)
    return patch


def reference(patch, stable):
    margin = cv2.distanceTransform(patch, cv2.DIST_L2, 3)
    if margin.max() < 3.:
        return None
    y, x = np.nonzero((margin >= min(7., max(2., .45*margin.max()))) & stable)
    return y, x


def window(patch):
    # The binary raster already incorporates fixed-point rounding and clipping.
    # Keep one zero where it exists for the 3x3 transform. Never invent a zero
    # beyond a true sensor edge, even if the projected face covers that edge.
    if patch.shape != SHAPE or patch.dtype != np.uint8 or not patch.flags.c_contiguous:
        return np.s_[0:patch.shape[0], 0:patch.shape[1]]
    x, y, w, h = cv2.boundingRect(patch)
    if not w:
        return None
    height, width = patch.shape
    # On OpenCV 4.10 with IPP a tight crop can change float32 distance bits.
    # Retain the sensor's horizontal alignment at both ends.
    left = max(0, (x-1)//BLOCK*BLOCK)
    right = min(width, (x+w+BLOCK)//BLOCK*BLOCK)
    return np.s_[max(y-1, 0):min(y+h+1, height), left:right]


def candidate(patch, stable):
    region = window(patch)
    if region is None:
        return None
    margin = cv2.distanceTransform(patch[region], cv2.DIST_L2, 3)
    peak = margin.max()
    if peak < 3.:
        return None
    y, x = np.nonzero((margin >= min(7., max(2., .45*peak))) & stable[region])
    y += region[0].start
    x += region[1].start
    return y, x


def verify(patch, stable):
    """Check every distance bit and every address in order before timing."""
    full = cv2.distanceTransform(patch, cv2.DIST_L2, 3)
    expanded = np.zeros_like(full)
    region = window(patch)
    if region is not None:
        expanded[region] = cv2.distanceTransform(patch[region], cv2.DIST_L2, 3)
    if not np.array_equal(expanded.view("u4"), full.view("u4")):
        raise AssertionError("distance bits changed")
    expected, actual = reference(patch, stable), candidate(patch, stable)
    if (expected is None) != (actual is None):
        raise AssertionError("face acceptance changed")
    if expected is not None and any(a.dtype != b.dtype or not np.array_equal(a, b)
                                    for a, b in zip(expected, actual, strict=True)):
        raise AssertionError("ordered native probes changed")


def cases():
    for name, corners in (
        ("thin", ((245,185), (272,192), (268,325), (243,320))),
        ("wall", ((215,179), (318,145), (323,298), (225,337))),
        ("roof", ((196,164), (296,121), (423,143), (335,201))),
        ("clipped", ((-8,-42), (136,20), (102,156), (-45,140))),
        ("wide", ((65,102), (557,65), (621,408), (20,438))),
        ("full", ((-1,-1), (640,-1), (640,480), (-1,480))),
    ):
        yield name, np.asarray(corners, dtype=float) + 1./32.


def benchmark(rounds=14):
    stable = np.random.default_rng(612).random(SHAPE) < .65
    stable.flags.writeable = False
    print("OpenCV", cv2.__version__, "NumPy", np.__version__, "threads", cv2.getNumThreads(),
          "IPP", cv2.ipp.useIPP() if hasattr(cv2, "ipp") else "unknown")
    print("face       ROI%   full_ms   roi_ms   delta_ms  (median, per face)")
    for name, quad in cases():
        patch = raster(quad)
        verify(patch, stable)
        fraction = patch[window(patch)].size / patch.size
        times = {reference: [], candidate: []}
        for n in range(rounds+2):
            for method in ((reference, candidate) if n % 2 else (candidate, reference)):
                start = perf_counter_ns()
                method(raster(quad), stable)
                elapsed = (perf_counter_ns()-start)/1.e6
                if n >= 2:
                    times[method].append(elapsed)
        baseline, small = (median(samples) for samples in times.values())
        print(f"{name:<8} {100*fraction:6.2f} {baseline:9.3f} {small:8.3f} {baseline-small:10.3f}")


if __name__ == "__main__":
    benchmark()
