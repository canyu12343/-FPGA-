"""Offline E99 burst diagnostics. No release decision, history or storage.

diagnose(frames, rays, box, zones=zones) examines one optical proposal.
partition(hits, zones) summarizes the same input to isolation.stationary_hits.
Both return plain scalars. A missing optical estimate is never zero motion.
"""
import cv2
import numpy as np

from udp_contest_v9 import DTYPE, reliable
from geometry_v11.panels import need
from geometry_v11.v19 import tracked_motion as tm
from geometry_v11.v20.reentry import isolation, line_light, photometry


def _hulls(box):
    masks = np.zeros((2, *tm.SHAPE), "u1")
    for image, (area, body) in zip(masks, tm.regions(box), strict=True):
        image[area] = body
    return masks


def partition(hits, zones):
    """Locate either veto, preserving the original two-eye bounding-box rule."""
    kept, moving = [], []
    for box, _ in hits:
        try:
            zones.disjoint(box)
        except ValueError as exc:
            if str(exc) != "motion_at_object":
                raise
            moving.append(box)
        else:
            kept.append(box)
    overlap = one_eye = bbox_only = 0
    for a in kept:
        for b in moving:
            if isolation.separate(a, b):
                continue
            overlap += 1
            polygons = _hulls(a) & _hulls(b)
            eyes = sum(int(bool(p.any())) for p in polygons)
            one_eye += eyes == 1
            bbox_only += eyes == 0
    return dict(kept=len(kept), moving=len(moving), overlap_pairs=overlap,
                bbox_only_pairs=bbox_only, single_eye_hull_pairs=one_eye,
                partition_veto=("motion_at_object" if moving and not kept else
                                "overlapping_motion" if overlap else "none"))


def _raw(frames, rays, filtered, out):
    """Cold seven-to-endpoint comparison. Do not read disparities here."""
    projected = []
    for eye, name in enumerate(tm.NAMES):
        reference = np.ascontiguousarray(frames[-1][name])
        original = np.zeros((238, 318), bool)
        retained = np.zeros(original.shape, "u1")
        comparisons = 0
        for frame in frames[:-1]:
            raw = np.ascontiguousarray(frame[name])
            delta = cv2.subtract(raw, reference, dtype=cv2.CV_16S)
            z = cv2.boxFilter(delta, cv2.CV_32F, (6, 6), normalize=True)[3:-2:2, 3:-2:2]
            cells = z[::3, ::3]
            center = float(np.median(cells))
            need(abs(center) <= 4., "global_lighting_change")
            sigma = max(1., 1.4826*float(np.median(abs(cells-center))))
            hot = abs(z.astype(float)-center)/(9.*sigma) > 1.
            original |= hot
            blocked = hot
            if filtered and hot.any():
                blocked = line_light.residual(z, hot)
                if blocked.any():
                    levels = cv2.boxFilter(raw, cv2.CV_32F, (6, 6), normalize=True)[3:-2:2, 3:-2:2]
                    blocked = photometry.peers(z, hot, blocked, levels, line_light._GROUP)
            comparisons += int(blocked.any())
            retained += blocked
        out[name+"_original"] = int(original.sum())
        out[name+"_retained"] = int(np.count_nonzero(retained))
        out[name+"_one_comparison"] = int((retained == 1).sum())
        out[name+"_all_seven"] = int((retained == 7).sum())
        out[name+"_comparisons"] = comparisons
        sites = np.zeros(tm.SHAPE, "u1")
        sites[3:-2:2, 3:-2:2] = retained != 0
        projected.append(rays.project(cv2.dilate(sites, tm.HALO), eye).astype("u1"))
    return projected


def _contact(hulls, projected, zones, out):
    a, b = projected
    body = hulls[0] | hulls[1]
    guard = cv2.dilate(body, tm.OUTLINE)
    direct = (hulls[0] & a) | (hulls[1] & b)
    sweep = cv2.dilate(b, tm.DISPARITIES, anchor=(95, 0))
    blocked = sweep | a
    protected = cv2.dilate(blocked, tm.WINDOW)
    # Counts are cumulative. The cold check intersects the SAME left-ray
    # protection mask with both projected hulls, including the 28 px margin.
    stages = (("own_eye", direct), ("cross_eye", body & (a | b)),
              ("sweep95", body & blocked), ("window14", body & protected),
              ("margin28", guard & protected))
    out.update({key+"_px": int(mask.sum()) for key, mask in stages})
    out["first_contact"] = next((key for key, mask in stages if mask.any()), "outside")
    out["projected_fraction"] = float((a | b).mean())
    out["protected_fraction"] = float(protected.mean())
    out["broad"] = bool(out["projected_fraction"] >= .08 or out["protected_fraction"] >= .22)
    if zones is not None:
        expected = zones.excluded
        need(expected.shape == tm.SHAPE and expected.dtype == bool, "motion_grid")
        out["zone_xor_px"] = int(np.count_nonzero(expected != protected))
        out["actual_guard_px"] = int((guard & expected).sum())
        if out["zone_xor_px"]:
            out["first_contact"] = "zone_mismatch"


def _silhouette(frames, name, box, out):
    """Measure a rigid image translation from independent silhouette normals.

    Fixed locations, both plateaus and stable polarity across all eight
    frames. Integrating a signed normalized step cancels gain and offset.
    A textureless face can still have well-measured edges. Any unresolved
    screen direction must stay unknown.
    """
    hull = cv2.convexHull(np.asarray(box[name], "f")).reshape(-1, 2)
    step = np.roll(hull, -1, axis=0)-hull
    length = np.linalg.norm(step, axis=1)
    use = length >= 18.
    out[name+"_edges"] = 0
    if use.sum() < 3:
        return None
    normal = step[use, ::-1]*[-1., 1.]/length[use, None]
    centers = hull[use, None]+np.linspace(.14, .86, 16)[:, None]*step[use, None]
    points = centers[:, :, None]+normal[:, None, None]*np.arange(-6., 7.)[:, None]
    inside = ((points >= 1.) & (points < [638., 478.])).all(axis=(-1, -2))
    grid = points.astype("f").reshape(-1, 13, 2)
    samples = np.stack([cv2.remap(f[name], grid, None, cv2.INTER_LINEAR)
                        for f in frames]).astype(float).reshape(8, len(normal), 16, 13)
    before = np.median(samples[..., :3], axis=-1)
    after = np.median(samples[..., -3:], axis=-1)
    contrast = after-before
    variation = abs(np.diff(samples, axis=-1)).sum(axis=-1)
    strong = ((abs(contrast) >= 16.) & (contrast*contrast[-1] > 0.)
              & (variation <= 1.6*abs(contrast)+12.)).all(axis=0) & inside
    levels = (samples[..., 3:-3]-before[..., None])/np.where(
        abs(contrast) >= 16., contrast, 1.)[..., None]
    offsets = 3.5-np.clip(levels, 0., 1.).sum(axis=-1)
    strong &= (abs(offsets) < 2.75).all(axis=0)
    index = np.flatnonzero(strong.sum(axis=1) >= 6)
    out[name+"_edges"] = len(index)
    if len(index) < 3:
        return None
    normals = normal[index]
    if np.linalg.cond(normals.T@normals) > 25.:
        return None
    diff = offsets-offsets[-1]
    displacement = np.stack([np.median(diff[:, i, strong[i]], axis=1) for i in index])
    xy, _, _, _ = np.linalg.lstsq(normals, displacement, rcond=None)
    out[name+"_normal_residual_px"] = float(abs(normals@xy-displacement).max())
    out[name+"_peak_px"] = float(np.linalg.norm(xy, axis=0).max())
    out[name+"_last_step_px"] = float(np.linalg.norm(xy[:, -2]))
    out[name+"_earlier_step_px"] = float(np.linalg.norm(np.diff(xy[:, :-1]), axis=0).max())
    return xy


def _q6(frames, left, out):
    """Independent fixed-ray comparison. Never transport depth by optical flow."""
    core = cv2.erode(left, np.ones((13, 13), "u1"), borderType=cv2.BORDER_CONSTANT, borderValue=0)
    y, x = np.nonzero(core[::4, ::4])
    out["q6_sites"] = len(y)
    if not len(y):
        return
    y, x = y*4, x*4
    q, c = (np.stack([f[key][y, x] for f in frames]) for key in ("disp_q", "conf"))
    valid = reliable(q, c) & ((c & 192) == 192)
    out["strong_fraction"] = float(valid.mean())
    out["confidence_flip_fraction"] = float((valid[:-1] != valid[1:]).mean())
    common = valid[1:] & valid[:-1]
    if common.any():
        jump = abs(np.diff(q.astype("i"), axis=0))
        out["jump_fraction"] = float((jump[common] > 24).mean())
    halves, confirmed = [], []
    for sl in (slice(4), slice(4, 8)):
        words = np.where(valid[sl], q[sl], 65535).astype("i")
        center = np.sort(words, axis=0)[valid[sl].sum(axis=0)//2, np.arange(len(y))]
        confirmed.append(((abs(words-center) <= 16) & valid[sl]).sum(axis=0) >= 2)
        halves.append(center)
    both = confirmed[0] & confirmed[1]
    out["q6_shared"] = int(both.sum())
    if both.any():
        delta = (halves[0][both]-halves[1][both])/64.
        out.update(q6_half_shift_px=float(np.median(delta)),
                   q6_half_scatter_px=float(np.median(abs(delta-np.median(delta)))),
                   q6_positive_fraction=float((delta > .375).mean()),
                   q6_negative_fraction=float((delta < -.375).mean()))


def diagnose(frames, rays, box, *, zones=None, filtered=True):
    """Read a single immutable cold burst. Nothing here can authorize a box."""
    need(len(frames) == 8 and all(f.dtype == DTYPE and f.shape == tm.SHAPE and
         not f.flags.writeable for f in frames), "read_only_burst")
    out = {"row_filter": bool(filtered)}
    hulls = _hulls(box)
    _contact(hulls, _raw(frames, rays, filtered, out), zones, out)
    a, b = [_silhouette(frames, k, box, out) for k in ("left", "right")]
    out["binocular_observed"] = a is not None and b is not None
    if out["binocular_observed"]:
        out["common_shift_px"] = float(np.linalg.norm((a+b)*.5, axis=0).max())
        out["eye_difference_px"] = float(np.linalg.norm(a-b, axis=0).max())
        out["axial_proxy_px"] = float(abs(a[0]-b[0]).max())
    _q6(frames, hulls[0], out)
    return out
