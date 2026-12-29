"""Read-only paired comparison of two proposed supports on the same exposures.

Nothing here estimates a replacement ground or authorizes a box. A and B are
exchangeable in the optical and Q6 comparisons. A front/rear lid, when present,
is used only to measure the geometric leverage of the support orientation.
"""
import cv2
import numpy as np


def _coeff(chart, cam):
    if isinstance(chart, np.ndarray):
        # ground.fit's unnormalised plane, available even on a split veto.
        p = np.asarray(chart, float)
        if p.shape != (3,) or not np.isfinite(p).all() or p[1] <= 0.:
            raise ValueError("bad_plane")
        return p
    if isinstance(chart, dict):
        n, h = chart["normal"], chart["height_mm"]
    else:
        n, h = chart.n, chart.h
    n = np.asarray(n, float)
    if (n.shape != (3,) or not np.isfinite(n).all() or not np.isclose(np.linalg.norm(n), 1.)
            or n[1] >= 0. or not np.isfinite(h) or h <= 0.):
        raise ValueError("bad_support")
    return -n*(cam["fx"]*cam["baseline_mm"]/h)


def _disp(p, cam, x, y):
    return (p[0]*((x-cam["cx"])/cam["fx"])+p[1]*((y-cam["cy"])/cam["fy"])
            +p[2]+cam["d_cx"])


def _midpoint(p, cam, x, y):
    # At midpoint x, left image abscissa is x + disparity/2. Solve the
    # implicit plane transfer exactly. d_cx is included in pixel disparity.
    den = 1.-.5*p[0]/cam["fx"]
    if 1.-p[0]/cam["fx"] <= 0.:
        raise ValueError("folded_plane_transfer")
    return _disp(p, cam, x, y)/den


def _outside(shape, boxes, zones):
    h, w = shape
    masks = np.zeros((2, h, w), "u1")
    if zones is not None:
        if zones.excluded.shape != shape or zones.excluded.dtype != np.bool_:
            raise ValueError("bad_motion_mask")
        masks[:] = zones.excluded
    bottom, xmin, xmax = 0., 0., float(w-1)
    for box in boxes:
        projected = []
        for i, eye in enumerate(("left", "right")):
            p = np.asarray(box[eye], float)
            if (p.shape != (8, 2) or not np.isfinite(p).all() or (p < 0.).any()
                    or (p >= [w, h]).any()):
                raise ValueError("clipped_hull")
            cv2.fillConvexPoly(masks[i], cv2.convexHull(np.rint(p*16.).astype("i4")), 1, shift=4)
            bottom = max(bottom, float(p[:, 1].max()))
            projected.append(p[::2, 0])  # base corners 0, 2, 4, 6
        center = np.mean(projected, axis=0)
        xmin, xmax = max(xmin, center.min()), min(xmax, center.max())
    return masks, bottom, xmin, xmax


def _linear(image, x, y):
    # Interpolate brightness only. Address and halo checks precede this call.
    i = np.floor(x).astype(int)
    t = x-i
    a = image[y, i].astype(float)
    return a+(image[y, i+1]-a)*t


def _ncc(pair, x, y, d):
    a, b = _linear(pair["left"], x+d*.5, y), _linear(pair["right"], x-d*.5, y)
    a -= a.mean(1, keepdims=True)
    b -= b.mean(1, keepdims=True)
    den = np.sqrt((a*a).sum(1)*(b*b).sum(1))
    return np.divide((a*b).sum(1), den, out=np.full(len(x), np.nan), where=den > 0.)


def _tiles(evidence, cam, a, b, masks):
    h, w = masks.shape[1:]
    # Fixed, disjoint eleven-pixel windows in the cyclopean image. Test the
    # same supports for both planes and both one-pixel negative controls.
    v, u = np.mgrid[6:h-5:12, 6:w-5:12]
    iy, ix = np.mgrid[-5:6, -5:6]
    x, y = u.reshape(-1, 1)+ix.ravel(), v.reshape(-1, 1)+iy.ravel()
    da, db = _midpoint(a, cam, x, y), _midpoint(b, cam, x, y)
    mid = (da+db)*.5
    fb, offset = cam["fx"]*cam["baseline_mm"], cam["d_cx"]
    # Mirror field_support.measurable on physical (principal-point corrected)
    # disparity, never on the address difference between image columns.
    keep = ((np.minimum(da, db)-offset > fb/9000.) &
            (np.maximum(da, db)-offset < fb/135.)).all(1)
    for d in (da, db, mid-1., mid+1.):
        for mask, sign in zip(masks, (.5, -.5)):
            j = np.floor(x+sign*d).astype(int)
            keep &= ((j >= 0) & (j < w-1)).all(1)
            j = j.clip(0, w-2)
            keep &= ~(mask[y, j] | mask[y, j+1]).any(1)
    x, y, da, db, mid = (m[keep] for m in (x, y, da, db, mid))
    # A single common native left address for the Q6 control. Do not select
    # addresses by residual, agreement with a chart, or measured intensity.
    j = np.rint(x+mid*.5).astype(int)
    z = evidence.med[0, y, j].astype(float)/64.
    valid = evidence.pairs[0, y, j] & (z-offset > fb/9000.) & (z-offset < fb/135.)
    native = valid.sum(1)
    qa = abs(z-_disp(a, cam, j, y))
    qb = abs(z-_disp(b, cam, j, y))
    gap = np.divide(((qa-qb)*valid).sum(1), native,
                    out=np.full(len(x), np.nan), where=native > 0)
    unseen = ~evidence.pairs[:, y, j].any((0, 2))
    rows = []
    for slot in (1, 2):
        # Native rectified stereo, frames 4 and 8. Do not use the eight-frame
        # averaged eyes or compare an exposure to its own warped copy.
        frame = evidence.items[slot]
        if any(frame[k].shape != (h, w) or frame[k].dtype != np.uint8 for k in ("left", "right")):
            raise ValueError("bad_rectified_pair")
        na, nb, minus, plus = (_ncc(frame, x, y, d) for d in (da, db, mid-1., mid+1.))
        rows.append((na, nb, (na+nb-minus-plus)*.5))
    return x[:, 60], y[:, 60], (db-da)[:, 60], gap, unseen, np.asarray(rows)


def _summary(selection, shift, native, photo):
    na, nb, contrast = photo.transpose(1, 0, 2)
    finite = selection & np.isfinite(photo).all((0, 1))
    q = selection & np.isfinite(native)
    result = dict(tiles=int(selection.sum()), optical=int(finite.sum()), q6_tiles=int(q.sum()))
    if q.any():
        result["q6_adv_b_px"] = float(np.median(native[q]))
    if not finite.any():
        return result
    delta = nb[:, finite]-na[:, finite]
    sharp = (contrast[:, finite] > 0.).all(0)
    # Compare directions on the same tiles. Separate medians on sparse Q6 and
    # abundant optical evidence can reverse signs just by changing locations.
    common = sharp & q[finite]
    want_a, want_b = (delta < 0.).all(0), (delta > 0.).all(0)
    q6 = native[finite]
    result.update(
        disparity_step_px=float(np.median(shift[finite])),
        abs_step_px=float(np.median(abs(shift[finite]))),
        ncc_a=float(np.median(na[:, finite])), ncc_b=float(np.median(nb[:, finite])),
        adv_b_half1=float(np.median(delta[0])), adv_b_half2=float(np.median(delta[1])),
        paired_a=int(want_a.sum()), paired_b=int(want_b.sum()),
        control_drop=float(np.median(contrast[:, finite])),
        sharp_both=int(sharp.sum()), common=int(common.sum()),
        q6_b_photo_a=int((common & (q6 > 0.) & want_a).sum()),
        q6_a_photo_b=int((common & (q6 < 0.) & want_b).sum()),
        both_a=int((common & (q6 < 0.) & want_a).sum()),
        both_b=int((common & (q6 > 0.) & want_b).sum()))
    return result


def _lid_transfer(lid, pa, pb, other):
    """Hold the same measured front fold and the same rear rays. No refit."""
    c = np.asarray(lid["corners"], float)
    if c.shape != (8, 3) or not np.isfinite(c).all() or not (c[:, 2] > 0.).all():
        raise ValueError("bad_lid")
    front = c[[1, 3]]
    rear = c[[5, 7]]
    direction = rear[0]-front[0]
    length = np.linalg.norm(direction)
    if not length > 0.:
        raise ValueError("bad_lid_depth")
    m = direction/length
    r = rear/rear[:, 2:]
    a, b = (-p/np.linalg.norm(p) for p in (pa, pb))
    if (np.any(r@a >= 0.) or np.any(r@b >= 0.) or np.any(front@a >= 0.)
            or np.any(front@b >= 0.)):
        return dict(observable=False)

    def span(n):
        return (r@m)*(front@n)/(r@n)-front@m

    # Rotate n about the camera x-axis. The front anchor stays fixed.
    dn = np.cross([1., 0., 0.], a)
    derivative = ((r@m)*((front@dn)*(r@a)-(front@a)*(r@dn))/(r@a)**2)*np.pi/180.
    delta = span(b)-span(a)
    out = dict(observable=True, front_clearance_mm=float(np.mean(-front@a)),
               rear_incidence_min=float(np.min(abs(r@a))),
               a_closure_mm=float(np.max(abs(span(a)-length))),
               pitch_mm_per_degree=float(derivative.mean()),
               fixed_ray_delta_mm=float(delta.mean()), endpoint_spread_mm=float(np.ptp(delta)))
    if other is not None:
        v = np.asarray(other["corners"], float)
        if v.shape != (8, 3) or not np.isfinite(v).all():
            raise ValueError("bad_other_lid")
        axis = v[5]-v[1]
        if not np.linalg.norm(axis) > 0.:
            raise ValueError("bad_other_depth")
        change = np.linalg.norm(axis)-length
        out["depth_axis_change_deg"] = float(np.rad2deg(np.arctan2(
            np.linalg.norm(np.cross(m, axis)), m@axis)))
        out["front_mid_shift_mm"] = float(np.linalg.norm(v[[1, 3]].mean(0)-front.mean(0)))
        out["actual_lid_delta_mm"] = float(change)
        out["unexplained_delta_mm"] = float(change-delta.mean())
    return out


def compare(evidence, cam, a, b, *, boxes=(), lid_a=None, lid_b=None, zones=None):
    """Fixed A/B hypotheses. Return only summary scalars, never a winner or plane.

    Pass both branches' silhouettes, even ones rejected later. Supply the
    unrefined lid proposals for the optional rear-edge sensitivity calculation.
    """
    pa, pb = _coeff(a, cam), _coeff(b, cam)
    boxes = tuple(v for v in (*boxes, lid_a, lid_b) if v is not None and "corners" in v)
    shape = evidence.med.shape[1:]
    if (len(shape) != 2 or min(shape) < 12 or evidence.med.shape != (3, *shape)
            or evidence.med.dtype != np.uint16 or evidence.pairs.dtype != np.bool_
            or evidence.pairs.shape != evidence.med.shape):
        raise ValueError("bad_evidence")
    masks, bottom, xmin, xmax = _outside(shape, boxes, zones)
    x, y, shift, native, unseen, photo = _tiles(evidence, cam, pa, pb, masks)
    lower = y >= shape[0]*.5
    parts = dict(upper=~lower, lower=lower, lower_no_vote=lower & unseen)
    if boxes:
        parts["below_hull"] = lower & (y-5 > bottom)
        parts["below_base"] = parts["below_hull"] & (x-5 >= xmin) & (x+5 <= xmax)
    report = {k: _summary(selection, shift, native, photo) for k, selection in parts.items()}
    norm_a, norm_b = np.linalg.norm(pa), np.linalg.norm(pb)
    report.update(hull_known=bool(boxes), excluded_pixels=int(masks.any(0).sum()),
                  height_delta_mm=float(cam["fx"]*cam["baseline_mm"]*(1./norm_b-1./norm_a)),
                  pitch_delta_deg=float(np.rad2deg(np.arcsin(pb[2]/norm_b)-np.arcsin(pa[2]/norm_a))))
    if lid_a is not None and "corners" in lid_a:
        other = lid_b if lid_b is not None and "corners" in lid_b else None
        report["lid"] = _lid_transfer(lid_a, pa, pb, other)
    return report
