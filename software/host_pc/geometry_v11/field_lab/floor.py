"""Recover a metric support surface independently from each native burst."""
import numpy as np
from udp_contest_v9 import reliable
from .. import burst, field_support, field_corner, panels
from ..panels import need


def samples(q, c, cam):
    """A supported measured code per ray. No averaging of depths or spatial fill."""
    need(q.ndim == 3 and q.shape == c.shape and len(q) in (4, 8)
         and q.dtype == np.uint16 and c.dtype == np.uint8, "invalid_depth")
    valid = reliable(q, c) & ((c & 192) == 192)
    count = valid.sum(0)
    ordered = np.sort(np.where(valid, q, np.uint16(65535)), axis=0)
    pick = np.take_along_axis(ordered, (count//2)[None], axis=0)[0]
    agree = valid & (abs(q.astype(np.int32)-pick.astype(np.int32)) <= 16)
    disp = pick.astype(np.float64)/64.-cam["d_cx"]
    ok = (agree.sum(0) >= len(q)//2) & field_support.measurable(disp, cam["fx"]*cam["baseline_mm"])
    return disp, ok


def dense(q, c, cam):
    """Use a coarse floor only to initialize a bounded, equal-area refit.

    A dense logo should not outweigh a large piece of floor in an area with
    sparse printed texture. Each 12 px tile gets at most one unit of influence.
    Workers fit both disjoint time halves independently.
    """
    plane, _ = field_support.one(q, c, cam)
    width, height = q.shape[2], q.shape[1]
    disp, ok = samples(q, c, cam)
    y, x = np.nonzero(ok)
    need(len(x) >= 120, "too_few_floor_returns")
    rays = panels.rays(np.column_stack((x, y)), cam)
    z = disp[y, x]
    band = np.clip(.013*z, .12, .50)
    idx = (y//12)*((width+11)//12)+x//12
    regional = .65+.6*(y > .55*height)+.2*(abs(x-cam["cx"]) > .33*width)
    for _ in range(8):
        scaled = abs(rays@plane-z)/band
        biweight = np.maximum(0., 1.-(scaled/2.5)**2)**2
        area = np.bincount(idx, weights=biweight)
        weights = regional*biweight/np.maximum(12., area[idx])
        a = (rays.T*weights)@rays
        need(np.linalg.cond(a) < 1.e5, "floor_ill_conditioned")
        next_plane = np.linalg.solve(a, (rays.T*weights)@z)
        step = np.linalg.norm(next_plane-plane)
        plane = next_plane
        if step < 1.e-4:
            break
    n = np.linalg.norm(plane)
    need(n > 0. and plane[1] > .45*n and plane[2] > .04*n
         and abs(plane[0]) < .45*n, "wall_or_ceiling")
    fb = cam["fx"]*cam["baseline_mm"]
    pred = rays@plane
    error = z-pred
    inlier = (abs(error) < band) & field_support.measurable(pred, fb)
    cells = len(np.unique(idx[inlier]))
    need(cells >= 50 and np.ptp(x[inlier]) > .42*width and np.ptp(y[inlier]) > .19*height
         and len(np.unique(idx[inlier & (y > .55*height)])) >= 30, "partial_floor")
    noise = max(1./64., 1.4826*float(np.median(abs(error[inlier]-np.median(error[inlier])))))
    return plane, dict(height_mm=float(fb/n), down_deg=float(np.rad2deg(np.arcsin(plane[2]/n))),
                       normal=(-plane/n).tolist(), cells=cells, sigma_px=noise)


def estimate(frames, cam):
    need(len(frames) == 8, "eight_native_frames_required")
    motion = burst.check([(f["raw_left"].copy(), f["raw_right"].copy()) for f in frames])
    need(motion <= 1., "moved_surface")
    q, c = (np.stack([f[k] for f in frames]) for k in ("disp_q", "conf"))
    h, w = q.shape[1:]
    corners = panels.rays(np.array([[x, y] for x in (0., w-1.) for y in (h//2, h-1.)]), cam)
    plane, metrics = dense(q, c, cam)
    checks = [dense(q[part], c[part], cam)[0] for part in (slice(4), slice(4, None))]
    differences = [float(np.max(abs(corners@(v-plane)))) for v in checks]
    need(max(differences) <= max(.5, 3.*metrics["sigma_px"]), "inconsistent_floor")
    chart = field_corner.Chart((metrics["normal"], metrics["height_mm"]), cam)
    return chart, dict(metrics, split_error_px=differences, motion=float(motion))
