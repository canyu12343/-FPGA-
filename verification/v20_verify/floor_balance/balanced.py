"""One fixed support allocation for the eight-frame plane, offline only.

In the original IRLS, a dense patch can keep its entire tile vote as it
drifts away: both its numerator and denominator shrink with the residual.
Here the denominator is the original count of measurable eight-frame rays.
The initial redescending weight and half coverage are fixed before solving
one convex Huber fit. No tile can recruit more rays as the plane moves.
The two half fits and every final check still see their original evidence.
"""
import numpy as np

from geometry_v11 import field_support, panels
from geometry_v11.optics import native, support
from geometry_v11.panels import need
from geometry_v11.v20.reentry import ground


def _allocate(seed, design, z, band, tile, region, both, lower, log):
    residual = z-design@seed
    s = np.maximum(0., 1.-(residual/(2.5*band))**2)**2
    population = np.bincount(tile)
    # Count two confirmed halves as two votes and an unpaired return as one.
    # No disparity comparison between the halves is used as a selector.
    base = region*s*np.where(both, 1., .5)/np.maximum(12, population[tile])
    if log is not None:
        old = region*s/np.maximum(12., np.bincount(tile, s)[tile])
        for key, mass in (("legacy_seed", old), ("fixed", base)):
            total = float(mass.sum())
            log[key+"_mass"] = total
            if total > 0.:
                log[key+"_lower_fraction"] = float(mass[lower].sum()/total)
                log[key+"_unpaired_fraction"] = float(mass[~both].sum()/total)
    return base


def _solve(seed, design, z, band, base, log):
    # Minimize sum base_i * huber(z_i - r_i.p, band_i). No step toward the
    # starting estimate is imposed, and the estimate is never a fallback.
    plane = seed
    for iteration in range(1, 33):
        error = abs(z-design@plane)
        weight = base*(band/np.maximum(error, band))
        normal = design.T*weight
        gram = normal@design
        condition = float(np.linalg.cond(gram))
        need(condition < 1.e5, "floor_ill_conditioned")
        updated = np.linalg.solve(gram, normal@z)
        change = float(np.linalg.norm(updated-plane))
        if log is not None:
            log.update(iterations=iteration, last_change=change, condition=condition)
            if iteration == 8:
                log["change_at_8"] = change
        if change < 1.e-4:
            return updated, gram, weight
        plane = updated
    raise ValueError("floor_not_converged")


def _diagnose(log, halves, seed, plane, corners, design, z, gram, weight, lower, both):
    # Attribute the actual signed drift at the worst split corner. Because
    # p solves Gp = R'Wz, each partition must sum to r.(p-seed).
    half = corners@(halves[0]-halves[1])*.5
    drift = corners@(plane-seed)
    index = int(np.argmax(abs(half)+abs(drift)))
    influence = design@np.linalg.solve(gram, corners[index])
    push = influence*weight*(z-design@seed)
    log.update(worst_corner=index, half_gap_px=float(abs(half).max()),
               center_drift_px=float(abs(drift).max()),
               corner_half_px=float(half[index]), corner_drift_px=float(drift[index]),
               lower_push_px=float(push[lower].sum()), upper_push_px=float(push[~lower].sum()),
               paired_push_px=float(push[both].sum()), unpaired_push_px=float(push[~both].sum()))


def _fit(evidence, cam, motion, log):
    need(0. <= motion <= 1., "moved_surface")
    halves = [support.dense(evidence, i, cam, numeric=ground)[0] for i in (1, 2)]
    seed = (halves[0]+halves[1])*.5
    fb = cam["fx"]*cam["baseline_mm"]
    h, w = evidence.med.shape[1:]
    q = evidence.med[0].astype(float)/64.-cam["d_cx"]
    y, x = np.nonzero(evidence.pairs[0] & field_support.measurable(q, fb))
    need(len(x) >= 120, "too_few_floor_returns")
    z = q[y, x]
    band = np.clip(.013*z, .12, .50)
    tile = (y//12)*((w+11)//12)+x//12
    lower = y > h*.55
    region = .65+.6*lower+.2*(abs(x-cam["cx"]) > w*.33)
    both = evidence.pairs[1, y, x] & evidence.pairs[2, y, x]
    design = panels.rays(np.column_stack((x, y)), cam)
    if log is not None:
        log.update(measurable=len(x), unpaired_fraction=float((~both).mean()))
    base = _allocate(seed, design, z, band, tile, region, both, lower, log)
    plane, gram, weight = _solve(seed, design, z, band, base, log)

    # Same raw masks, unweighted full-field support, lower-image quorum,
    # MAD and four-corner disproof as reentry.ground.fit.
    norm = np.linalg.norm(plane)
    need(plane[1] > .45*norm and plane[2] > .04*norm and abs(plane[0]) < .45*norm
         and fb/4500. < norm < fb/60., "wall_or_ceiling")
    pred = design[:, 0]*plane[0]+design[:, 1]*plane[1]+plane[2]
    good = (abs(z-pred) < band) & field_support.measurable(pred, fb)
    cells = len(np.unique(tile[good]))
    need(cells >= 50 and np.ptp(x[good]) > w*.42 and np.ptp(y[good]) > h*.19
         and len(np.unique(tile[good & lower])) >= 30, "partial_floor")
    need((np.histogram(x[good], 6, (0, w))[0] >= 4).sum() >= 4, "no_horizontal_span")
    u, v, d, _ = ground.sample(evidence, 0, cam)
    prediction = panels.rays(np.column_stack((u, v)), cam)@plane
    eligible = field_support.measurable(prediction, fb)
    supported = eligible & (abs(d-prediction) < np.clip(.013*d, .12, .50))
    need(supported.sum() >= max(50, eligible.sum()*.12), "weak_floor_consensus")
    residual = (z-pred)[good]
    sigma = max(1./64., 1.4826*float(np.median(abs(residual-np.median(residual)))))
    rays = panels.rays(np.array([[a, b] for a in (0., w-1.) for b in (h*.5, h-1.)]), cam)
    error = [float(np.max(abs(rays@(p-plane)))) for p in halves]
    limit = max(.50, 3.*sigma)
    if log is not None:
        _diagnose(log, halves, seed, plane, rays, design, z, gram, weight, lower, both)
        log.update(max_error_px=max(error), limit_px=limit, sigma_px=sigma, cells=cells,
                   paired_inliers=int(both[good].sum()), unpaired_inliers=int((~both[good]).sum()))
    need(max(error) <= limit, "inconsistent_floor")
    stats = dict(height_mm=float(fb/norm), down_deg=float(np.rad2deg(np.arcsin(plane[2]/norm))),
                 normal=(-plane/norm).tolist(), cells=cells, sigma_px=sigma,
                 split_error_px=error, motion=float(motion))
    return native.Chart((stats["normal"], stats["height_mm"]), cam), stats


def fit(evidence, cam, motion):
    """Same input, result schema and rejection style as local.ground.fit."""
    return _fit(evidence, cam, motion, None)


def fit_with_log(evidence, cam, motion, log):
    """Same solve, recording only scalar diagnostics even on a veto."""
    log.clear()
    try:
        output = _fit(evidence, cam, motion, log)
    except ValueError as exc:
        log["reason"] = str(exc)[:80]
        raise
    log["reason"] = "ok"
    return output
