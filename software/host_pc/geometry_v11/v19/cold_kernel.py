"""Explicitly built first-model kernels. No I/O or compilation on import."""
import ctypes as ct
from functools import lru_cache
from hashlib import sha256
import os
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve()
SOURCE = HERE.with_name("cold_scan.cpp")
OUTPUT = HERE.parents[4]/".sim_out/v19/cold_native"
SHAPE = (480, 640)
FLAGS = ("-std=c++17", "-O3", "-Wall", "-Wextra", "-Werror", "-static", "-shared",
         "-fno-fast-math", "-ffp-contract=off", "-Wl,--no-insert-timestamp")


def need(ok, reason):
    # Keep standalone builds independent of the camera stack and its OpenCV setup.
    if not ok:
        from ..panels import Rejected
        raise Rejected(reason)


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def paths():
    if SOURCE.resolve() != SOURCE or SOURCE.is_symlink():
        raise RuntimeError("redirected cold source")
    key = sha256((digest(SOURCE)+" "+" ".join(FLAGS)).encode("ascii")).hexdigest()
    path = OUTPUT/("cold_"+key[:20]+".dll")
    return path, path.with_suffix(".sha256")


@lru_cache(maxsize=1)
def library():
    if os.name != "nt" or ct.sizeof(ct.c_void_p) != 8 or not SOURCE.is_file():
        return None
    path, stamp = paths()
    if (path.resolve() != path or stamp.resolve() != stamp or
            path.is_symlink() or stamp.is_symlink()):
        raise RuntimeError("redirected cold kernel")
    if not path.exists() and not stamp.exists():
        return None
    if (not path.is_file() or not stamp.is_file() or
            stamp.read_text("ascii").strip() != digest(path)):
        raise RuntimeError("cold_kernel_digest")
    lib = ct.CDLL(str(path))
    pair = [ct.c_void_p, ct.c_size_t]
    lib.stereo_delta.argtypes = pair*6+[ct.c_double, ct.c_size_t]+pair
    lib.stereo_columns.argtypes = pair*6+[ct.c_double]+pair
    lib.stereo_strips.argtypes = pair*3+[ct.c_size_t]+pair*2
    lib.stereo_stack.argtypes = pair*5
    lib.stereo_offsets.argtypes = pair*10
    for method in (lib.stereo_delta, lib.stereo_columns, lib.stereo_strips,
                   lib.stereo_stack, lib.stereo_offsets):
        method.restype = ct.c_int
    return lib


def _args(*arrays):
    return tuple(value for arr in arrays for value in (arr.ctypes.data, arr.size))


def _double(a):
    return np.require(a, dtype=np.float64, requirements=("C", "A"))


def strips(x, a, index, minimum):
    """Return sorted strip medians or delegate out-of-domain bins to NumPy."""
    x, a = _double(x), _double(a)
    k = np.require(index, dtype=np.int64, requirements=("C", "A"))
    if (x.ndim != 1 or x.shape != k.shape or x.shape != a.shape or x.size > 640*480 or
            not 0 < minimum <= 640*480):
        raise RuntimeError("unexpected strip layout")
    work, out = np.empty(2*x.size), np.empty((8192, 2))
    count = library().stereo_strips(*_args(x, a, k), minimum, *_args(work, out))
    if count == -1:
        return None
    if not 0 <= count <= len(out):
        raise RuntimeError("invalid strip data")
    return out[:count].copy()


def stack(key, rise, height, width):
    """Bin count and extrema only. Native sample eligibility stays in uprights."""
    k = np.require(key, dtype=np.int64, requirements=("C", "A"))
    v = _double(rise)
    if k.ndim != 1 or k.shape != v.shape or k.size > 640*480 or (height, width) != (720, 384):
        raise RuntimeError("unexpected upright grid")
    acc = np.zeros((height, width), "f")
    lo, hi = np.full(acc.size, np.inf, "f"), np.zeros(acc.size, "f")
    if library().stereo_stack(*_args(k, v, acc, lo, hi)):
        raise RuntimeError("invalid upright grid")
    return acc, lo, hi


def _model(chart, eyes):
    if (len(eyes) != 2 or any(im.dtype != np.uint8 or im.shape != SHAPE or
                            not im.flags.c_contiguous for im in eyes)):
        raise RuntimeError("unexpected eye layout")
    model = _double(chart.scan)
    if model.shape != (2, 14):
        raise RuntimeError("invalid projection model")
    return model


def columns(chart, eyes, x, y, a, level):
    """Signed response components for the 61-row or 51-row vertical pass."""
    model = _model(chart, eyes)
    x, y, a = map(_double, (x, y, a))
    step = 8 if a.size == 1 else 4
    need(0 < x.size < 32767, "invalid_probe")
    if not (x.ndim == 1 and step < x.size and
            ((step == 8 and y.shape == (61, 1)) or
             (step == 4 and a.shape == x.shape and y.shape == (51, x.size)))):
        raise RuntimeError("unexpected column layout")
    out = np.empty((2, 3, x.size-step))
    rc = library().stereo_columns(*_args(model, *eyes, x, y, a), level, *_args(out))
    if rc == 1:
        raise RuntimeError("invalid projection model")
    need(rc == 0, "chart_behind_camera")
    return out.transpose(1, 0, 2)


def offsets(chart, image, eye, x, y, a, grid, gaussian, limits):
    """Return the selected polarity, its weights and a per-row validity mask."""
    if (eye not in (0, 1) or image.shape != SHAPE or image.dtype != np.uint8 or
            not image.flags.c_contiguous):
        raise RuntimeError("unexpected eye layout")
    model = _double(chart.scan[eye])
    x, y, a, grid, gaussian, limits = map(_double, (x, y, a, grid, gaussian, limits))
    need(0 < x.size < 32767, "invalid_probe")
    if (model.shape != (14,) or x.ndim != 1 or x.shape != y.shape or x.shape != a.shape
            or grid.shape != (49,) or gaussian.shape != (43,) or limits.shape != (4,)):
        raise RuntimeError("unexpected offset layout")
    weights, mask = np.empty((x.size, 43)), np.empty((2, x.size), "u1")
    rc = library().stereo_offsets(*_args(model, image, x, y, a, grid, gaussian,
                                         limits, weights, mask))
    if rc == 1:
        raise RuntimeError("invalid projection model")
    need(rc == 0, "chart_behind_camera")
    return weights, mask[0].view(bool), mask[1].view(bool)


def delta(chart, eyes, x, y, a, offset):
    """Both eyes, delta between y+offset and y-offset, including valid masks."""
    model = _model(chart, eyes)
    x, y, a = map(_double, (x, y, a))
    if (y.ndim != 2 or
            x.shape not in (y.shape, y.shape[1:]) or a.shape not in (y.shape, y.shape[1:])):
        raise RuntimeError("unexpected scan layout")
    need(0 < min(y.shape) and max(y.shape) < 32767 and y.size <= 16777216, "invalid_probe")
    out = np.empty((2, *y.shape))
    rc = library().stereo_delta(*_args(model, *eyes, x, y, a), offset, y.shape[1], *_args(out))
    if rc == 1:
        raise RuntimeError("invalid projection model")
    need(rc == 0, "chart_behind_camera")
    return out
