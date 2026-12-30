"""Sparse fixed-address floor evidence from STILL only. No retained images."""
from dataclasses import dataclass
from hashlib import sha256

import numpy as np

from ...panels import need
from .. import hd_probe, still_fast, wire

# The largest shifted sample needs four horizontal interpolator taps. The
# wider 11x11 native support and 4 px hull allowance both fit in the moat.
PITCH = 32
MOAT = 14
Y, X = np.mgrid[16:720:PITCH, 16:1280:PITCH].reshape(2, -1)
DX = np.array([0, -5, 5, 0, 0])
DY = np.array([0, 0, 0, -5, 5])
XX, YY = X[:, None]+DX, Y[:, None]+DY
SHAPE = (2, len(X), len(DX))
PARITY = ((X//PITCH + Y//PITCH) & 1).astype(bool)


@dataclass(frozen=True, repr=False)
class Support:
    signatures: tuple
    images: str
    medians: bytes
    reason: str = "ok"

    def bind(self, visit):
        need(self.reason == "ok", self.reason)
        need(self.signatures == visit.signatures and self.images == picture_id(visit)
             and len(self.medians) == 2*int(np.prod(SHAPE)), "different_support")
        return np.frombuffer(self.medians, dtype="<u2").reshape(SHAPE).astype(float)/128.


def picture_id(visit):
    h = sha256()
    seen = []
    for eyes in (visit.train, visit.check):
        need(eyes is not None and len(eyes) == 2, "missing_optical_pair")
        for image in eyes:
            need(type(image) is np.ndarray and image.dtype == np.uint8
                 and image.shape == hd_probe.HD and image.flags.c_contiguous,
                 "full_rectified_pair_required")
            need(not any(np.shares_memory(image, old) for old in seen), "aliased_half")
            seen.append(image)
            h.update(image)
    return h.hexdigest()


def half(q, flags):
    """Twice the central median in Q6 units. Zero denotes insufficient support."""
    need(q.shape == flags.shape and q.shape[0] == 4, "four_samples_required")
    good = wire.reliable(q, flags)
    n = good.sum(0)
    values = np.sort(np.where(good, q, np.uint16(65535)), axis=0)
    a = np.take_along_axis(values, (np.maximum(0, n-1)//2)[None], axis=0)[0]
    b = np.take_along_axis(values, (n//2)[None], axis=0)[0]
    return np.where(n >= 2, a.astype(np.uint32)+b, 0).astype("<u2")


def sample(first, visit):
    """Call before releasing the same eight STILL buffers passed to _prepare."""
    try:
        need(visit.initial is not None, "missing_seed")
        signatures = still_fast.inspect(first)
        need(signatures == visit.signatures, "different_burst")
        rows = []
        for part in (first[:4], first[4:]):
            q, flags = (np.stack([f[key][YY, XX] for f in part]) for key in ("disp_q", "conf"))
            rows.append(half(q, flags))
        return Support(signatures, picture_id(visit), np.stack(rows).tobytes())
    except (ValueError, TypeError, AttributeError, IndexError, KeyError) as exc:
        return Support((), "", b"", str(exc)[:80] or "unsupported_still")


def prediction(cam, up, height):
    """Floor disparity in left pixel coordinates, including principal shift."""
    need(np.isfinite(height) and height > 0. and up[1] < -.72 and abs(up[0]) < .25,
         "not_ground")
    dot = up[0]*(XX-cam["cx"])/cam["fx"] + up[1]*(YY-cam["cy"])/cam["fy"] + up[2]
    return cam["d_cx"] - cam["fx"]*cam["baseline_mm"]*dot/height


def supported(rows, expected):
    """The centre and most of its footprint must be actual reliable returns."""
    good = (rows > 0.) & (abs(rows-expected) <= .75)
    return good[..., 0] & (good.sum(-1) >= 3)


def exterior(cam, observations, boxes, q):
    """A common two-eye exclusion for every old and joint silhouette."""
    right = X-q[:, 0]
    keep = ((right >= MOAT) & (right < cam["width"]-MOAT) &
            (q.min(1) > max(cam["d_cx"], 0.)+2.) & (q.max(1) < 94.))
    for box in [v.initial for v in observations]+list(boxes):
        for key, x in (("left", X), ("right", right)):
            points = np.asarray(box[key])
            need(points.shape == (8, 2) and np.isfinite(points).all(), "bad_silhouette")
            low, high = points.min(0)-MOAT, points.max(0)+MOAT
            keep &= (x < low[0]) | (x > high[0]) | (Y < low[1]) | (Y > high[1])
    return keep


def broad(ids, cam):
    """Each fold must see a two-dimensional, spatially distributed plane."""
    u = (X[ids]-cam["cx"])/cam["fx"]
    v = (Y[ids]-cam["cy"])/cam["fy"]
    need(len(u) >= 24 and np.ptp(u) > .22 and np.ptp(v) > .10, "narrow_floor")
    design = np.c_[u, v]
    design = (design-design.mean(0))/design.std(0)
    need(np.linalg.cond(design) < 5., "diagonal_floor")
