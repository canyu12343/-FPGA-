"""Current-frame stereo patch tracking with independent reacquisition and no coasting."""
from collections import deque
from types import SimpleNamespace
import numpy as np
from udp_contest_v9 import reliable
from .. import panels as p, measure, visible
from ..field_lab import panel
from ..quality import extent
from ..panels import need
from . import cadence


def refit(data, cam, anchor, seed):
    """The last projection restricts searches only. All four lines and the
    depth plane must be recovered from this exposure (in both eyes)."""
    left, right, q, c = data
    poly = np.asarray(anchor["left"], float)
    u = np.linspace(.07, .93, 43)[None, :, None]
    v = np.linspace(.07, .93, 33)[:, None, None]
    grid = ((1.-v)*((1.-u)*poly[0]+u*poly[1])+v*((1.-u)*poly[3]+u*poly[2]))
    x, y = np.rint(grid).astype(int).transpose(2, 0, 1)
    disp, conf = q[y, x], c[y, x]
    valid = reliable(disp, conf) & ((conf & 192) == 192)
    need(valid.sum() >= 90, "low_coverage")
    cloud = np.column_stack([x[valid], y[valid], disp[valid]/64.])
    n, dist, noise = p.pencil(cloud, cam)
    need(noise < .35, "changed_plane")
    pred = cam["fx"]*cam["baseline_mm"]/dist*(p.rays(cloud[:, :2], cam)@n)+cam["d_cx"]
    mask = abs(pred-cloud[:, 2]) < max(.4, 2.8*noise)
    need(mask.mean() > .74, "occluded_surface")
    iy, ix = np.nonzero(valid)
    sectors = np.bincount((ix[mask] >= x.shape[1]//2).astype(int)+
                          2*(iy[mask] >= x.shape[0]//2), minlength=4)
    need(min(sectors) >= 8, "partial_surface")
    rays = p.rays(poly, cam)
    need(min(rays@n) > .1, "grazing")
    xyz = rays*(dist/(rays@n))[:, None]
    center = xyz.mean(0)
    scale = center[2]/cam["fx"]
    need(scale > 0., "behind_camera")
    e = p.unit((xyz[1]-xyz[0])+(xyz[2]-xyz[3]))
    basis = np.column_stack([e, np.cross(n, e)])
    inferred = (xyz-center)@basis/scale
    lo = (inferred[0]+inferred[3])*.5
    hi = (inferred[1]+inferred[2])*.5
    lo[1] = (inferred[0, 1]+inferred[1, 1])*.5
    hi[1] = (inferred[2, 1]+inferred[3, 1])*.5
    need(min(hi-lo) >= 17., "short_surface")
    patch = SimpleNamespace(center=center, basis=basis, scale=scale)
    fit = [panel.scan(data, cam, patch, np.eye(2), lo, hi, axis, side, 5.)
           for axis, side in ((0, -1), (0, 1), (1, -1), (1, 1))]
    offsets, angles, w, score = np.array(fit).T
    shift = np.average(angles, weights=w)
    need(abs(shift) < .045 and max(abs(angles)) < .095, "moving_border")
    l, r, t, b = offsets
    need(min(r-l, b-t) >= 17., "short_border")
    corners = center+scale*np.array([[l,t], [r,t], [r,b], [l,b]])@(basis@p.rotate(shift)).T
    uv = [p.project(corners, cam, i) for i in (0, 1)]
    need(all(np.isfinite(a).all() and (a >= 4.).all() and
             (a < np.array(left.shape[::-1])-4.).all() for a in uv), "clipped_panel")
    face = dict(n=n, corners=corners, offset=dist, sig=noise, scale=scale)
    outside = visible.exterior(face, cam, q, c)
    need(sum(side["farther"] > .25 for side in outside) >= 2 and
         sum(side["inside"] > .2 for side in outside) >= 3 and
         max(side["continues"] for side in outside) < .5, "unknown_exterior")
    xy = np.r_[uv[0].min(0), uv[0].max(0)]
    return dict(left=uv[0].tolist(), right=uv[1].tolist(), corners=corners.tolist(), normal=n.tolist(),
                n=int(mask.sum()), sigma_px=noise, observed=[(r-l)*scale, (b-t)*scale],
                xyz=corners.mean(0).tolist(), exterior=outside, contrast=score.tolist(),
                proposal_iou=visible.correspondence(xy, seed), thickness_observed=False)


def agree(a, b):
    if a is None or b is None:
        return False
    if np.max(abs(np.log(np.array(a["observed"])/b["observed"]))) > .033:
        return False
    if abs(a["xyz"][2]/b["xyz"][2]-1.) > .02:
        return False
    for key in ("left", "right"):
        delta = np.linalg.norm(np.asarray(a[key])-b[key], axis=1)
        if delta.max() > 4.5 or delta.mean() > 2.8:
            return False
    return True


def fit(data, cam, seed):
    try:
        return panel.observe(data, cam, seed)["plane"], ""
    except measure.NUMERIC as exc:
        return None, str(exc)[:72]


def allowed(meta):
    need(meta.get("loc_ok") and not meta.get("loc_error"), "unverified_locator")
    need(cadence.binocular(meta), "poor_signal")
    need(abs(meta["dt"]) <= 1., "unsynchronized")


def lineage(meta):
    r = meta["frame"]
    return (r["epoch"], r["cal"], r["generation"], meta["rx_generation"])


class Tracker:
    """Never synthesize an observation in a frame where the detector failed."""
    def __init__(self):
        self.records = deque(maxlen=5)
        self.outline = None
        self.last = None
        self.anchor = None
        self.since = 0

    def reset(self):
        self.records.clear()
        self.outline = None
        self.anchor = self.last = None
        self.since = 0

    def update(self, meta, data):
        f = meta["frame"]
        if self.last is not None:
            old = self.last
            elapsed = int(f["tick"])-int(old["frame"]["tick"])
            increment = (f["id"]-old["frame"]["id"]) & 0xffffffff
            if (lineage(old) != lineage(meta) or not 0 < increment <= 3 or
                    not 0 < elapsed <= 3_600_000):
                self.reset()
        self.last = meta
        try:
            allowed(meta)
        except measure.NUMERIC as exc:
            self.reset()
            return dict(reason=str(exc), stable=False, votes=0, mode="off")
        seed = meta["hw"]
        current = None
        mode = "detect"
        reason = ""
        if self.anchor is not None:
            try:
                current = refit(data, meta["cam"], self.anchor, seed)
                mode = "refit"
                self.since += 1
            except measure.NUMERIC as exc:
                reason = str(exc)[:72]
        if current is None or (self.since >= 12 and self.since % 4 == 0):
            check, failed = fit(data, meta["cam"], seed)
            if current is None:
                current, mode = check, "detect"
                reason = failed or ""
                self.since = 0
            elif agree(current, check):
                current, mode = check, "reacquired"
                self.since = 0
            elif self.since >= 24:
                current = None
                reason = "recheck_failed"
                self.since = 0
        # Independent acquisition can attach to an internal printed stripe.
        # A recently verified outer border is only a counter-hypothesis.
        # This frame has to support its four sides, two views and depth.
        if self.outline is not None:
            old_tick,outer = self.outline
            if not 0 < int(f["tick"])-old_tick <= 27_000_000:
                self.outline = None
            elif extent.challenge(data,meta["cam"],outer,current):
                try:
                    refined = refit(data,meta["cam"],outer,seed)
                    need(agree(refined,outer),"changed_outer")
                    current,mode = refined,"reacquired_outer"
                except measure.NUMERIC:
                    current,mode,reason = None,"conflict","nested_outline"
                self.since = 0
        self.records.append(current)
        votes = sum(agree(current, v) for v in self.records)
        self.anchor = current if votes >= 2 else None
        out = dict(reason=(reason if current is None else "collecting" if votes < 3 else ""),
                   votes=int(votes), stable=votes >= 3, mode=mode)
        if out["stable"]:
            self.outline = int(f["tick"]),current
            out["plane"] = current
        return out
