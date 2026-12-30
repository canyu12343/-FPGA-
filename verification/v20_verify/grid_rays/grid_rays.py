"""Sparse VGA rectification displacement from the registered mapping alone.

At an integer output pixel p, the FPGA samples raw coordinates Q(p)/16.
G(p) = rectified_lens_projection(Q(p)/16) - p.  Fractional positions
interpolate the displacements of contributing output pixels. No frames,
disparities, rig adjustments or metrology results are inputs to this module.
"""
from hashlib import sha256
import importlib.util
import json
from pathlib import Path
from types import MappingProxyType
from zlib import crc32

import cv2
import numpy as np


ROOT = Path(__file__).resolve().parents[3]
RIG = ROOT/"verification/teammate_field_kit/same_rig"
CALIB = RIG/"calib_640x480.json"
BINDING = RIG/"binding.json"
GENERATOR = ROOT/"verification/sim_python/calib_and_lut.py"
SOURCES = (Path(__file__).resolve(), CALIB, BINDING, GENERATOR)
CALIB_SHA = "2d1fad7a900ccaef92dee87d21f67fcb3d74aab326fcd0f9e8c2bd2e94f1601e"
FIT_SHA = "5362d60a841cd2634ab592927bb4df616387697732d25e995c214cc5058dcf01"
GRID_SHA = "de11f9d8e58bc74c124f582e7d95cc528e060aebf8681fda652e60bc16f29695"
GRID_CRC = 0x89BD83FB
W, H = 640, 480
CHUNK = 1024


def _need(test, reason):
    if not test:
        raise ValueError(reason)


def _registered():
    _need(all(p.resolve() == p and p.is_file() for p in SOURCES), "missing_or_redirected_source")
    payload = CALIB.read_bytes().replace(b"\r\n", b"\n")
    binding = json.loads(BINDING.read_bytes())
    _need(sha256(payload).hexdigest() == CALIB_SHA
          == binding["files"][CALIB.relative_to(ROOT).as_posix()]
          and binding["fit_sha256"] == FIT_SHA and binding["protocol"] == "OSV8"
          and binding["images"] == 0, "calibration_binding")
    record = json.loads(payload)
    _need(record["valid"] is True and record["size"] == [W, H]
          and record["source_mode"] == "pg200_osc9_raw_corners"
          and record["fit_sha256"] == FIT_SHA, "different_calibration")
    return record


def _matrices(record):
    eyes = []
    for side in ("1", "2"):
        optics = tuple(np.asarray(record[k+side], dtype=np.float64) for k in "KDRP")
        k, d, r, p = optics
        _need(k.shape == r.shape == (3, 3) and p.shape == (3, 4) and d.size == 5
              and all(np.isfinite(a).all() for a in optics)
              and np.allclose(r@r.T, np.eye(3), atol=1.e-9, rtol=0.), "invalid_lens")
        for a in optics:
            a.flags.writeable = False
        eyes.append(optics)
    return tuple(eyes)


def _camera(eyes, cam):
    p, q = (optics[3] for optics in eyes)
    _need(np.array_equal(p[:, :2], q[:, :2]) and np.array_equal(p[1:], q[1:])
          and p[0, 3] == 0. and q[0, 3] < 0. and min(p[0, 0], p[1, 1]) > 0.,
          "wrong_projection")
    expected = dict(fx=float(p[0, 0]), fy=float(p[1, 1]), cx=float(p[0, 2]), cy=float(p[1, 2]),
                    d_cx=float(p[0, 2]-q[0, 2]), baseline_mm=float(-q[0, 3]/q[0, 0]))
    if cam is not None:
        _need(all(k in cam and abs(float(cam[k])-v) < 1.e-9 for k, v in expected.items())
              and ("width" in cam) == ("height" in cam)
              and (cam.get("width", W), cam.get("height", H)) == (W, H), "different_camera")
    return MappingProxyType(expected)


def _nodes(eyes):
    # Import only the original node generator, without changing sys.path
    # or loading any image, calibration fitter or acquisition driver.
    spec = importlib.util.spec_from_file_location("_grid_lut_source", GENERATOR)
    generator = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(generator)
    nodes = np.empty((31, 41, 4), dtype="<i2")
    for i, optics in enumerate(eyes):
        x, y = cv2.initUndistortRectifyMap(*optics, (W, H), cv2.CV_32FC1)
        nodes[..., 2*i:2*i+2] = generator.generate_compressed_lut(x, y)
        del x, y
    raw = nodes.tobytes()
    _need(len(raw) == 10168 and crc32(raw) == GRID_CRC and sha256(raw).hexdigest() == GRID_SHA,
          "grid_not_identical")
    return np.frombuffer(raw, dtype="<i2").reshape(31, 41, 4)


def _q4(nodes, x, y):
    """Integer output pixels to signed raw Q4 addresses, one eye, no clipping."""
    i, j = x >> 4, y >> 4
    u, v = (x & 15).astype(np.int32)[:, None], (y & 15).astype(np.int32)[:, None]
    upper = (16-u)*nodes[j, i]+u*nodes[j, i+1]
    lower = (16-u)*nodes[j+1, i]+u*nodes[j+1, i+1]
    q = ((16-v)*upper+v*lower+128) >> 8
    # Even an exact integer address needs all four source neighbours.
    valid = ((q >= 0) & (q < ((W-1)*16, (H-1)*16))).all(axis=1)
    return q, valid


def _rectify(raw, optics):
    k, d, r, p = optics
    # P2's fourth column represents the physical baseline; using it here
    # would add the parallax twice. We are rectifying one ray at infinity.
    projection = np.ascontiguousarray(p[:, :3])
    ideal = cv2.undistortPointsIter(raw[:, None, :], k, d, r, projection,
                                     (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS,
                                      40, 1.e-12)).reshape(-1, 2)
    # Reject failed numerical inversions. This is a round trip in the
    # same fixed lens, not a residual to a measured or fitted landmark.
    a = (ideal-p[:2, 2])/[p[0, 0], p[1, 1]]
    rays = np.column_stack((a, np.ones(len(a))))@r
    back = cv2.projectPoints(rays, np.zeros(3), np.zeros(3), k, d)[0].reshape(-1, 2)
    ok = (rays[:, 2] > 0.) & (np.max(abs(back-raw), axis=1) <= 1.e-7)
    return ideal, ok


def _patch(x, y, nodes, optics):
    # Work on a bounded set of active, finite, in-frame output coordinates.
    lx = x.astype(np.int32)
    ly = y.astype(np.int32)
    fx, fy = x-lx, y-ly
    delta = np.zeros((len(x), 2), dtype=np.float64)
    valid = np.ones(len(x), dtype=bool)
    for offx, wx in ((0, 1.-fx), (1, fx)):
        for offy, wy in ((0, 1.-fy), (1, fy)):
            w = wx*wy
            ids = np.flatnonzero((w > 0.) & valid)
            if not len(ids):
                continue
            u, v = lx[ids]+offx, ly[ids]+offy
            q, good = _q4(nodes, u, v)
            valid[ids[~good]] = False
            if not good.any():
                continue
            raw = q[good].astype(np.float64)/16.
            ideal, converged = _rectify(raw, optics)
            dest = ids[good]
            valid[dest[~converged]] = False
            delta[dest] += w[dest, None]*(ideal-np.column_stack((u[good], v[good])))
    delta[~valid] = np.nan
    return delta, valid


class GridRays:
    """Callable rectified pixel displacement in pixel units, with validity."""

    def __init__(self, eyes, nodes, cam=None):
        self.camera = _camera(eyes, cam)
        self._eyes = eyes
        self._nodes = nodes

    def __call__(self, x, y, eye):
        """Return (dx, dy, valid) with broadcast(x,y).shape, 0 left / 1 right.

        Non-finite or invalid positions return two NaNs and False. Eye is
        a scalar integer. A bad eye or incompatible array shape is an error.
        """
        _need(isinstance(eye, (int, np.integer)) and not isinstance(eye, (bool, np.bool_))
              and eye in (0, 1), "eye_must_be_0_or_1")
        eye = int(eye)
        xx, yy = np.broadcast_arrays(np.asarray(x), np.asarray(y))
        _need(xx.dtype.kind in "iuf" and yy.dtype.kind in "iuf", "numeric_coordinates_required")
        delta = np.full((xx.size, 2), np.nan)
        valid = np.zeros(xx.size, dtype=bool)
        nodes = self._nodes[..., 2*eye:2*eye+2]
        for start in range(0, xx.size, CHUNK):
            sl = slice(start, start+CHUNK)
            a = np.asarray(xx.flat[sl], dtype=np.float64)
            b = np.asarray(yy.flat[sl], dtype=np.float64)
            use = np.flatnonzero(np.isfinite(a) & np.isfinite(b)
                                 & (a >= 0.) & (a <= W-1) & (b >= 0.) & (b <= H-1))
            if len(use):
                delta[start+use], valid[start+use] = _patch(
                    a[use], b[use], nodes, self._eyes[eye])
        return (delta[:, 0].reshape(xx.shape), delta[:, 1].reshape(xx.shape),
                valid.reshape(xx.shape))


def load(cam=None):
    """Create G once per process. Optional cam must match the registered VGA rig."""
    eyes = _matrices(_registered())
    return GridRays(eyes, _nodes(eyes), cam)
