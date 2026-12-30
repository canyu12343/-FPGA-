"""Installation board geometry. Pure NumPy, no camera update or measurement authority."""
import numpy as np


# Row-major columns, then rows. Distinct measured pitches, centered on the board.
GRID = np.indices((6, 9))[::-1].reshape(2, -1).T - [4., 2.5]
EYE = np.array([0., 1.])[None, :, None]
RAD = 180./np.pi


def _need(test, reason):
    if not test:
        raise ValueError(reason)


def _basis(p):
    """Down normal, transverse and in-plane depth axes."""
    r, t = p[:2]
    c, s = np.cos(r), np.sin(r)
    n = np.array([s*np.cos(t), c*np.cos(t), np.sin(t)])
    x = np.array([c, -s, 0.])
    return n, x, np.cross(n, x)


def _pose(cam, xy, uv, eye, offset):
    """Metric homography seed for one eye and one placement, no depth input."""
    scale = np.sqrt(np.mean(xy**2))
    a = np.c_[xy/scale, np.ones(len(xy))]
    b = (uv-[cam["cx"]-eye*(cam["d_cx"]+offset), cam["cy"]])/[cam["fx"], cam["fy"]]
    z = np.zeros_like(a)
    m = np.vstack([np.c_[a, z, -a[:, :2]*b[:, :1]],
                   np.c_[z, a, -a[:, :2]*b[:, 1:]]])
    coeff, _, rank, _ = np.linalg.lstsq(m, b.T.ravel(), rcond=None)
    _need(rank == 8, "homography_rank")
    h = np.r_[coeff, 1.].reshape(3, 3)
    u, sv, vt = np.linalg.svd(h[:, :2], full_matrices=False)
    _need(sv[1] > .5*sv[0], "nonrigid_grid")
    col, row = (u @ vt).T
    normal = np.cross(col, row)
    hand = np.sign(normal[1])
    _need(abs(normal[1]) > .50, "not_table")
    centre = scale*h[:, 2]/sv.mean()
    centre[0] += eye*cam["baseline_mm"]
    return normal*hand, centre, col, hand


def _seed(cam, views, pitch, eye, offset, fixed):
    seeds = [_pose(cam, GRID*pitch, v[eye], eye, offset) for v in views]
    normals, centres, cols, hands = map(np.array, zip(*seeds))
    down = normals.mean(0)
    down /= np.linalg.norm(down)
    p = np.array([np.arctan2(down[0], down[1]), np.arcsin(down[2]),
                  (centres @ down).mean(), offset]) if fixed is None else fixed
    _, x, y = _basis(p)
    loc = np.c_[centres @ x, centres @ y, np.arctan2(cols @ y, cols @ x)]
    return np.r_[p, loc.ravel()], hands[:, None]


def _project(cam, pitch, p, hand):
    """Analytic Jacobian, including the two *fixed* pitch columns for propagation."""
    n, x, y = _basis(p)
    u, v, yaw = p[4:].reshape(-1, 3).T[:, :, None]
    c, s = np.cos(yaw), np.sin(yaw)
    i, j = GRID.T
    a = u + c*i*pitch[0] - hand*s*j*pitch[1]
    b = v + s*i*pitch[0] + hand*c*j*pitch[1]
    xyz = p[2]*n + a[..., None]*x + b[..., None]*y
    depth = xyz[:, None, :, 2]
    _need(np.all(depth > 0.), "behind_camera")
    ray = xyz[:, None, :, :2] - EYE[..., None]*[cam["baseline_mm"], 0.]
    ray /= depth[..., None]
    focal = np.array([cam["fx"], cam["fy"]])
    pred = ray*focal+[cam["cx"], cam["cy"]]
    pred[..., 0] -= EYE*(cam["d_cx"]+p[3])

    d = np.zeros(xyz.shape+(len(p)+2,))
    ct, st = np.cos(p[1]), np.sin(p[1])
    d[..., 0] = (p[2]*ct+b*st)[..., None]*x - a[..., None]*(ct*n+st*y)
    d[..., 1] = b[..., None]*n - p[2]*y
    d[..., 2] = n
    for t in range(len(hand)):
        k = 4+3*t
        d[t, ..., k] = x
        d[t, ..., k+1] = y
        d[t, ..., k+2] = (a[t]-u[t])[:, None]*y - (b[t]-v[t])[:, None]*x
    d[..., -2] = (c*i)[..., None]*x + (s*i)[..., None]*y
    d[..., -1] = (hand*j)[..., None]*(c[..., None]*y-s[..., None]*x)
    jac = d[:, None, :, :2] - ray[..., None]*d[:, None, :, 2:3]
    jac *= (focal/depth[..., None])[..., None]
    jac[..., 0, 3] = -EYE
    return pred, jac


def _run(cam, views, pitch, *, eye=None, offset=0., fixed=None):
    """Joint fit, one eye at fixed offset, or pose only on a held plane."""
    p, hand = _seed(cam, views, pitch, eye or 0, offset, fixed)
    eyes = (0, 1) if eye is None else (eye,)
    active = np.arange(len(p))
    if fixed is not None:
        active = active[4:]
    elif eye is not None:
        active = active[active != 3]
    damping = 1.e-4
    pred, jac = _project(cam, pitch, p, hand)
    for _ in range(32):
        r = (pred-views)[:, eyes].ravel()
        j = jac[:, eyes][..., active].reshape(-1, len(active))
        scale = np.linalg.norm(j, axis=0)
        _need(np.all(scale > 0.), "null_column")
        a = j/scale
        rhs = a.T @ r
        if np.max(abs(rhs)) < 1.e-8:
            break
        step = np.linalg.solve(a.T @ a+damping*np.eye(len(active)), rhs)
        trial = p.copy()
        trial[active] -= step/scale
        photo, design = _project(cam, pitch, trial, hand)
        after = (photo-views)[:, eyes].ravel()
        improvement = r @ r - after @ after
        if improvement > 0.:
            p, pred, jac = trial, photo, design
            damping = max(1.e-10, damping*.25)
            if improvement <= 1.e-12*(1.+r @ r):
                break
        else:
            damping *= 10.
    else:
        raise ValueError("lm_not_converged")
    j = jac[:, eyes][..., active].reshape(-1, len(active))
    sv = np.linalg.svd(j/np.linalg.norm(j, axis=0), compute_uv=False)
    _need(sv[-1] > 1.e-5*sv[0], "weak_geometry")
    n = _basis(p)[0]
    _need(n[1] > .5 and p[2] > 0., "invalid_table")
    record = dict(rank=len(active), condition=float(sv[0]/sv[-1]),
                  up=(-n).tolist(), height_mm=float(p[2]), offset_px=float(p[3]))
    return p, pred-views, jac, record


def _uncertainty(p, jac, residual, pitch_sigma, eye_sigma, point_sigma):
    """First-order propagation through the full fit, including pose nuisance.

    No sqrt(8) benefit. Only 12 effective point votes per 54-corner eye.
    Four fixed eye x/y shifts persist across all placements. The two
    independent print pitches also persist across every measurement.
    """
    j = jac.reshape(-1, len(p)+2)
    design = j[:, :-2]
    scale = np.linalg.norm(design, axis=0)
    gain = np.linalg.pinv(design/scale)[:4]/scale[:4, None]
    # Convert roll/pitch increments to a local tangent vector in degrees.
    gain[:2] *= np.array([np.cos(p[1]), 1.])[:, None]*RAD
    dof = residual.size-len(p)
    scatter = max(point_sigma, np.linalg.norm(residual)/np.sqrt(dof))
    random = gain*scatter*np.sqrt(len(GRID)/12.)
    eye = gain.reshape(4, len(residual), 2, len(GRID), 2).sum(axis=(1, 3)).reshape(4, 4)
    printing = -gain @ j[:, -2:]
    correlated = np.c_[eye*eye_sigma, printing*pitch_sigma]

    def summary(rms):
        return dict(angle_deg=float(np.linalg.norm(rms[:2])), height_mm=float(rms[2]),
                    height_rel=float(rms[2]/p[2]), offset_px=float(rms[3]))

    def component(m):
        return summary(np.linalg.norm(m, axis=1))

    total = component(np.c_[random, correlated])
    return dict(corners=component(random), eye=component(eye*eye_sigma),
                pitch_x=component(printing[:, :1]*pitch_sigma[0]),
                pitch_y=component(printing[:, 1:]*pitch_sigma[1]), total=total,
                coherent_envelope=summary(abs(correlated).sum(1)),
                offset_within_0p10_px=total["offset_px"] <= .10,
                eye_jacobian=eye.tolist(), pitch_jacobian=printing.tolist())


def _compare(record, reference):
    angle = float(RAD*np.arccos(np.clip(np.dot(record["up"], reference["up"]), -1., 1.)))
    rel = record["height_mm"]/reference["height_mm"]-1.
    shift = record["offset_px"]-reference["offset_px"]
    record.update(angle_deg=angle, height_drift_rel=rel, offset_drift_px=shift)
    _need(angle <= .10 and abs(rel) <= .0025, "plane_drift")
    _need(abs(shift) <= .10, "offset_drift")


def _check(err, row):
    # Never average away an opposite disparity or epipolar error by placement.
    row.update(rms_px=float(np.sqrt(np.mean(err**2))), peak_px=float(np.max(abs(err))),
               stereo_px=(err[:, 0]-err[:, 1]).mean(axis=1).tolist())
    _need(row["rms_px"] <= .35 and row["peak_px"] <= 1.25, "reprojection")
    _need(np.max(np.abs(row["stereo_px"])) <= .10, "stereo_drift")


def fit(cam, corners, pitch_mm, *, pitch_sigma_mm, eye_sigma_px=.10, point_sigma_px=.15):
    """Fit an independent common table, at measured column/row pitches in mm.

    corners[half, stop, eye, corner, uv] uses 2×3×2×54×2 rectified pixels,
    or a 6×9 row-major grid instead of 54. Preserve physical point order
    between eyes and halves. Offset is ADDED to the registered d_cx.
    Only train coordinates enter the returned plane. All other fits veto.
    """
    checks = {}
    result = dict(candidate=None, checks=checks, uncertainty=None, diagnostic_only=True,
                  publishable=False, metric_authorized=False)
    stage = "input"
    try:
        _need(all(np.isfinite(cam[k]) for k in ("cx", "cy", "d_cx"))
              and all(0. < cam[k] < np.inf for k in ("fx", "fy", "width", "height",
                                                      "baseline_mm")), "camera")
        y = np.asarray(corners, float)
        _need(y.shape in ((2, 3, 2, 54, 2), (2, 3, 2, 6, 9, 2)) and
              np.all((y >= 0.) & (y < [cam["width"], cam["height"]])), "corners")
        train, held = y.reshape(2, 3, 2, 54, 2)
        pitch, sigma = np.asarray(pitch_mm, float), np.asarray(pitch_sigma_mm, float)
        _need(pitch.shape == sigma.shape == (2,) and np.isfinite([pitch, sigma]).all()
              and (pitch > 0.).all() and (sigma >= 0.).all() and 0. <= eye_sigma_px < np.inf
              and 0. < point_sigma_px < np.inf, "pitch_or_uncertainty")
        centre = train[:, 0].mean(1)/[cam["fx"], cam["fy"]]
        a, b = np.triu_indices(3, k=1)
        _need(np.min(np.linalg.norm(centre[a]-centre[b], axis=1)) >= .04,
              "repeated_placement")

        stage = "train"
        p, residual, jac, base = _run(cam, train, pitch)
        checks[stage] = base
        uncertainty = _uncertainty(p, jac, residual, sigma, eye_sigma_px, point_sigma_px)
        result["uncertainty"] = uncertainty
        _check(residual, base)
        stage = "locked"
        checks[stage] = {}
        _check(residual+train-held, checks[stage])
        # Independent second-half fit. The mono controls never re-estimate
        # the intercept. Each predicts the eye it did not use to fit poses.
        for stage, eye in (("held", None), ("left", 0), ("right", 1)):
            _, err, _, row = _run(cam, held, pitch, eye=eye, offset=0. if eye is None else p[3])
            checks[stage] = row
            _check(err, row)
            _compare(row, base)
        for i in range(3):
            stage = "drop"+str(i)
            q, err, _, row = _run(cam, train[np.arange(3) != i], pitch)
            checks[stage] = row
            _check(err, row)
            _compare(row, base)
            # Only left-eye in-plane variables of the unseen board may move.
            _, err, _, cross = _run(cam, held[i:i+1], pitch, eye=0, fixed=q[:4])
            row["transfer"] = cross
            _check(err, cross)
        stage = "uncertainty"
        total = uncertainty["total"]
        _need(total["height_rel"] <= .0025 and total["angle_deg"] <= .10, "weak_plane")
        _need(uncertainty["corners"]["offset_px"] <= .10, "weak_disparity")
        result.update(reason="ok", candidate={k: base[k] for k in ("up", "height_mm", "offset_px")})
    except (ValueError, TypeError, KeyError, IndexError, ArithmeticError,
            np.linalg.LinAlgError) as exc:
        result.update(reason=str(exc)[:80], failed_at=stage)
    return result
