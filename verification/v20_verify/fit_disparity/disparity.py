"""Signed VGA corner residuals. Neither a depth map nor a calibration writer."""
import cv2
import numpy as np
from calib_and_lut import generate_compressed_lut

SIZE = (640, 480)
EDGE = np.array(SIZE) - 1


def need(condition, message):
    if not condition:
        raise ValueError(message)


def camera(record):
    c = {k: np.asarray(record[k], float) for k in "K1 D1 K2 D2 R T R1 R2 P1 P2".split()}
    c["T"] = c["T"].reshape(3)
    p, q = c["P1"], c["P2"]
    need(tuple(record["size"]) == SIZE and p.shape == q.shape == (3, 4)
         and p[0, 0] > 0. and np.allclose(p[[1, 2]], q[[1, 2]])
         and np.isclose(p[0, 0], q[0, 0]) and p[0, 3] == 0. and q[0, 3] < 0.
         and np.allclose(c["R2"] @ c["R"], c["R1"], atol=1.e-7)
         and np.allclose(c["R2"] @ c["T"], [-record["baseline_mm"], 0., 0.], atol=1.e-6)
         and np.isclose(-q[0, 3], record["baseline_mm"] * p[0, 0]), "inconsistent_geometry")
    c.update(fb=-q[0, 3], dc=p[0, 2] - q[0, 2])
    return c


def grid(c):
    # Only the geometric coordinate transform is generated, never an image.
    nodes = np.empty((31, 41, 4), "<i2")
    for eye, key in enumerate("12"):
        args = [c[k + key] for k in "KDRP"]
        xy = cv2.initUndistortRectifyMap(*args, SIZE, cv2.CV_32FC1)
        nodes[..., 2*eye:2*eye+2] = generate_compressed_lut(*xy)
        del xy
    return nodes


def raster(nodes, uv):
    """Bilinear between integer output pixels, AFTER the per-pixel Q4 rounding."""
    pixels = np.floor(uv).astype(np.int32)
    a, b = (uv - pixels).T[:, :, None]
    def address(i, j):
        x, y = (pixels + [i, j]).T
        u, v = x >> 4, y >> 4
        r, t = (x & 15)[:, None], (y & 15)[:, None]
        return (((16-t)*((16-r)*nodes[v, u] + r*nodes[v, u+1])
                 + t*((16-r)*nodes[v+1, u] + r*nodes[v+1, u+1]) + 128) >> 8) / 16.
    return ((address(0, 0)*(1.-a) + address(1, 0)*a)*(1.-b)
            + (address(0, 1)*(1.-a) + address(1, 1)*a)*b)


def inverse(nodes, raw, start):
    point = start.copy()
    inside = lambda x: ((x >= 0.) & (x < EDGE)).all(axis=1)
    good = inside(point)
    for _ in range(18):
        point[good] += raw[good] - raster(nodes, point[good])
        good &= inside(point)
    need(np.all(abs(raster(nodes, point[good]) - raw[good]) < .001), "unresolved_grid_inverse")
    return point, good


def left_depth(board, left, c):
    """Both the primary pose and its planar alternatives use only raw L."""
    k, d = c["K1"], c["D1"]
    ok, rv, tv = cv2.solvePnP(board, left, k, d)
    count, rs, ts, _ = cv2.solvePnPGeneric(board, left, k, d, flags=cv2.SOLVEPNP_IPPE)
    need(ok and count, "no_pose")
    candidates = []
    for r, t in [(rv, tv), *zip(rs, ts, strict=True)]:
        r, t = cv2.solvePnPRefineLM(board, left, k, d, r.copy(), t.copy())
        xyz = board @ cv2.Rodrigues(r)[0].T + t.reshape(3)
        rect = xyz @ c["R1"].T
        if not (np.isfinite(rect).all() and np.min(rect[:, 2]) > 0. and np.min(xyz[:, 2]) > 0.):
            continue
        residual = cv2.projectPoints(board, r, t, k, d)[0].reshape(-1, 2) - left
        rms = float(np.sqrt(np.mean(np.sum(residual**2, axis=1))))
        candidates.append((rms, rect[:, 2]))
    need(candidates, "cheirality")
    candidates.sort(key=lambda pair: pair[0])
    rms, z = candidates[0]
    # Report sensitivity to an alternative within one Q4 address unit of
    # the best left residual. Never choose a pose from its right residual.
    gap = max([np.max(abs(c["fb"]/q - c["fb"]/z)) for err, q in candidates
               if err - rms <= 1./16.])
    return z, rms, float(gap)


def evaluate(board, pair, c, nodes):
    need(pair.shape == (2, 54, 2) and np.isfinite(pair).all()
         and np.median(pair[0, :, 0] - pair[1, :, 0]) > 0., "bad_correspondence")
    objects = np.ascontiguousarray(board, dtype=float)
    z, rms, gap = left_depth(objects, np.ascontiguousarray(pair[0], float), c)
    expected = c["fb"] / z
    ideal, q4 = [], []
    good = np.ones(54, bool)
    for i, key in enumerate("12"):
        raw = np.ascontiguousarray(pair[i], float)
        args = [c[k + key] for k in "KDRP"]
        uv = cv2.undistortPointsIter(raw.reshape(-1, 1, 2), *args, (3, 24, 1.e-11)).reshape(54, 2)
        value, valid = inverse(nodes[..., i*2:i*2+2], raw, uv)
        ideal.append(uv)
        q4.append(value)
        good &= valid
    expect = np.c_[expected + c["dc"], np.zeros(len(z))]
    delta = np.array([ideal[0]-ideal[1], q4[0]-q4[1]]) - expect
    need(np.isfinite(delta).all() and np.all(expected + delta[0, :, 0] > 0.)
         and np.all(expected[good] + delta[1, good, 0] > 0.), "bad_disparity")
    return dict(error=delta, q4_mask=good, expected=expected, z=z, rms=rms, gap=gap,
                position=pair[0].mean(axis=0))


def slope(x, y, location=None):
    """Centred slope and delete-one range. No extrapolated intercept."""
    x, y = np.asarray(x, float), np.asarray(y, float)
    need(len(x) == len(y) and len(x) >= 6, "too_few_poses")
    slopes = []
    for j in [-1, *range(len(x))]:
        keep = np.arange(len(x)) != j
        u, v = x[keep], y[keep]
        if np.ptp(u) < .1*np.median(u):
            return dict(status="narrow_depth")
        design = np.ones((len(u), 1))
        if location is not None:
            uv = np.asarray(location)[keep]
            design = np.c_[design, uv - uv.mean(axis=0)]
        coeff, _, rank, _ = np.linalg.lstsq(design, u, rcond=None)
        residual = u - design @ coeff
        if rank != design.shape[1] or np.linalg.norm(residual) < 1.e-7:
            return dict(status="depth_confounded")
        slopes.append(100.*float(residual @ v / (residual @ residual)))
    return dict(pct=slopes[0], delete_one_pct=[min(slopes[1:]), max(slopes[1:])])
