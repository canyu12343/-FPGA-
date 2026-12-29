"""Read-only scalar diagnostics for the signed view132 visit. Print JSON only."""
import os
for _key in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS",
             "NUMEXPR_NUM_THREADS", "VECLIB_MAXIMUM_THREADS", "BLIS_NUM_THREADS"):
    os.environ[_key] = "1"

import json
import sys
if __package__:
    from . import access
else:
    import access
from audit_playback import need
import cv2
import numpy as np

cv2.setNumThreads(1)
THRESHOLD = .18


def scores(p):
    """Expose both sides of Occupancy.ends in order, including the unvisited side."""
    x, brightness, edge, absolute, raw_rho, scale = p.slab()
    z = np.arange(12, len(x)-12)
    rho = np.maximum(raw_rho, -.2)
    signal = np.mean([rho[z+4*j]-rho[z-4*j] for j in (1, 2, 3)], axis=0)
    texture = np.minimum(.25, edge[z]/98) + np.minimum(.16, absolute[z]/130)
    sides = []
    for name, d, start, limit in zip(("left", "right"), (1, -1), (p.l, p.h),
                                     p.limits(), strict=True):
        weight = np.exp(-.5*((x[z]-start)/(.56*p.margin))**2)
        rank = (texture+d*signal)*weight
        near = abs(x[z]-start) < p.margin
        allowed = near & ((x[z]-limit)*d <= 0)
        need(allowed.any() and np.isfinite(rank).all(), "invalid_search")
        prior = np.where(near, rank, -2.)
        valid = np.where(allowed, rank, -2.)
        i, j = int(prior.argmax()), int(valid.argmax())

        def candidate(k):
            t = z[k]
            return dict(u=float(x[t]), in_support=bool(allowed[k]), score=float(rank[k]),
                        over_threshold=float(rank[k]-THRESHOLD), y8=float(brightness[t]),
                        edge=float(edge[t]), abs_edge=float(absolute[t]), texture=float(texture[k]),
                        column_std=float(scale[t]), rho=float(raw_rho[t]),
                        signed_rho_step=float(d*signal[k]), gaussian=float(weight[k]),
                        inward_from_start=float(d*(x[t]-start)),
                        inward_from_limit=float(d*(x[t]-limit)))

        passed = bool(valid[j] > THRESHOLD)
        why = ("ok" if passed else "best_removed_by_support" if prior[i] > THRESHOLD
               else "below_threshold_even_before_support")
        sides.append(dict(side=name, inward=d, start=float(start), limit=float(limit),
                          allowed_columns=int(allowed.sum()), searched_columns=int(near.sum()),
                          passes=passed, diagnosis=why, best=candidate(j),
                          before_support=candidate(i)))
    return sides


def verify_scores(p, sides):
    """Require agreement with the production method and its first failing side."""
    failures = [i for i, side in enumerate(sides) if not side["passes"]]
    try:
        ends = p.ends()
    except ValueError as exc:
        need(str(exc) == "no_supported_transition" and failures
             and len(p.removed) == failures[0], "endpoint_disagreement")
        return sides[failures[0]]["side"]
    need(not failures and np.array_equal(ends, [s["best"]["u"] for s in sides]),
         "endpoint_disagreement")
    return None


def project(p, u, v):
    """Upright coordinates to the two rectified sensors at the slab's d0."""
    c = p.s.cam
    rx, ry, rz = np.moveaxis(p.rays(u, v), -1, 0)
    need((rz > .1).all(), "behind_projection")
    left = c["cx"] + p.f*rx/rz
    row = c["cy"] + c["fy"]*ry/rz
    right = left-(p.d0/rz + c["d_cx"])
    return left, right, row, rz


def native(p, frames, u, v):
    """Nearest unique left-indexed Q6 locations, never interpolate disparity."""
    from geometry_v11.v20 import wire
    left, _, row, rz = project(p, u, v)
    h, w = frames[0].shape
    good = (left >= 0) & (left <= w-1) & (row >= 0) & (row <= h-1)
    points = np.rint(np.stack([left[good], row[good]], axis=1)).astype(int)
    points, at = np.unique(points, axis=0, return_index=True)
    if not len(points):
        return dict(sites=0)
    x, y = points.T
    q, flags = (np.stack([f[key][y, x] for f in frames]) for key in ("disp_q", "conf"))
    ok = wire.reliable(q, flags)
    n = ok.sum(0)
    repeated = (n >= 5) & (ok[:4].sum(0) >= 2) & (ok[4:].sum(0) >= 2)
    # These are diagnostic samples on the full native plane. Scene itself
    # also tests disparity magnitude and the right margin at a 4 px stride.
    diff = (q/64. - (p.d0/rz[good][at] + p.s.cam["d_cx"]))[ok]
    return dict(sites=len(x), observations=int(ok.size), reliable=int(ok.sum()),
                usable_fraction=float(ok.mean()), in_range=int(((q > 0) & (q < 6144)).sum()),
                by_frame=ok.sum(1).tolist(), repeat_5_and_2_each=int(repeated.sum()),
                native_disparity_px=float(np.median(q[ok])/64.) if ok.any() else None,
                disparity_minus_projection_px=float(np.median(diff)) if diff.size else None)


def slab_rows(p):
    return p.t + np.linspace(.16, .8, min(111, int(p.height*.66)))*p.height


def coordinates(p, u, direction):
    """Three samples along the vertical, in virtual and both rectified views."""
    v = slab_rows(p)
    ix = [0, len(v)//2, len(v)-1]
    left, right, row, _ = project(p, u, v)
    def uv(x):
        return np.stack((x[ix], row[ix]), axis=1).tolist()
    outside = project(p, u-direction*p.radius, v)[0]
    return dict(u=u, v=v[ix].tolist(), rect_left_uv=uv(left), rect_right_uv_at_d0=uv(right),
                radius_in_rect_left_x_px=np.abs(outside-left)[ix].tolist())


def columns(p, frames, u, direction):
    """Report the exact slab projection and neighbouring luminance and Q6."""
    v = slab_rows(p)
    cols = []
    for delta in (-8, -4, 0, 4, 8):
        xu = u + direction*delta
        dx = np.array([xu-direction, xu, xu+direction])
        eyes = []
        for eye in (0, 1):
            slab = p.image(eye, dx, v[:, None], p.d0)
            change = slab[:, 2]-slab[:, 0]
            eyes.append(dict(y8=float(slab[:, 1].mean()), inward_gradient=float(change.mean()),
                             absolute_gradient=float(np.abs(change).mean())))
        cols.append(dict(inward_px=delta, u=xu, left=eyes[0], right=eyes[1],
                         native_left=native(p, frames, xu, v)))
    return dict(coordinates(p, u, direction), columns=cols)


def footprint(p, side):
    """Counts and quarter coverage of the five virtual foreground columns."""
    x, y, q = p.data
    band = (y >= p.t+.14*p.height) & (y <= p.t+.83*p.height)
    centers = side["start"] + side["inward"]*p.s.step*np.arange(5)
    groups = []
    for u in centers:
        here = band & (abs(x-u) <= p.s.step*.5)
        cover = np.unique(np.minimum(3, np.floor((y[here]-p.t)*4/p.height).astype(int)))
        n = int(here.sum())
        groups.append(dict(u=float(u), n=n, vertical_quarters=cover.tolist(),
                           robust=n >= 3 and len(cover) >= 3,
                           virtual_disparity_px=float(np.median(q[here])) if n else None))
    pair = next((i for i in range(4) if groups[i]["robust"] and groups[i+1]["robust"]), None)
    expected = (side["start"] + side["inward"]*p.margin if pair is None
                else centers[pair] + side["inward"]*p.radius)
    need(expected == side["limit"], "limit_disagreement")
    return dict(first_robust_pair=pair, groups=groups)


def diagnose(p, frames):
    sides = scores(p)
    first = verify_scores(p, sides)
    for side in sides:
        side["foreground"] = footprint(p, side)
        side["start_projection"] = coordinates(p, side["start"], side["inward"])
        side["limit_projection"] = coordinates(p, side["limit"], side["inward"])
        u = side["best"]["u"]
        side["projection"] = columns(p, frames, u, side["inward"])
        if side["before_support"]["u"] != u:
            side["before_support_projection"] = columns(
                p, frames, side["before_support"]["u"], side["inward"])
    return dict(first_failed=first, threshold_strictly_above=THRESHOLD,
                foreground_points=len(p.data[0]), virtual_reference_disparity_px=float(p.d0),
                margin=float(p.margin), support_radius=float(p.radius), sides=sides)


def main():
    need(len(sys.argv) == 1, "fixed_view132_only")
    import psutil
    proc = psutil.Process()
    proc.cpu_affinity(proc.cpu_affinity()[-1:])
    if os.name == "nt":
        proc.nice(psutil.BELOW_NORMAL_PRIORITY_CLASS)
    frames, cam, event = access.load()
    from geometry_v11.v20 import still_fast, extent
    still_fast.inspect(frames)
    p = extent.Occupancy(extent.Scene(frames, cam))
    result = diagnose(p, frames)
    need(result["first_failed"] is not None, "failed_to_reproduce")
    result.update(live_sha256=access.SEAL, diagnostic_only=True, synthetic=True,
                  metric_authorized=False, issued=35, still=[39, 46], held_out=[47, 49],
                  release=129, original_reason=event["reason"])
    if os.name == "nt":
        result["peak_working_mib"] = proc.memory_info().peak_wset/2**20
    print(json.dumps(result, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
