"""A single frozen inverse-scale parameter and two independent vetoes."""
import numpy as np

from ... import measure
from ...joint import lines
from ...panels import need
from .corners import independent_indices, redetected


def statistics(sites, shift):
    """All errors are pixel equivalents at the old centre depth."""
    x = sites.displacement
    n = len(x)
    counts = np.bincount(sites.axis, minlength=3).tolist()
    report = dict(n=n, faces=counts)
    if n < 3:
        return report
    y = sites.xy.mean(axis=1)
    y -= y.mean(axis=0)
    u, s, _ = np.linalg.svd(y, full_matrices=False)
    v = sites.xy[:, 0, 1]-sites.xy[:, 1, 1]
    med = np.median(x)
    # Extreme leave-one-out medians always occur after deleting one of
    # the two extreme values. A single bad site cannot determine the sign.
    ordered = np.sort(x)
    influence = max(abs(np.median(z)-med) for z in (ordered[1:], ordered[:-1]))
    gain = abs(x)-abs(x-shift)
    checks = [np.ones(n, bool)]
    for face, count in enumerate(counts):
        if count >= 2:
            checks.append(sites.axis == face)
    if n >= 6:
        for coord in u.T:
            half = coord > np.median(coord)
            if min(half.sum(), (~half).sum()) >= 2:
                checks.extend((half, ~half))
    report.update(shift_px=float(med), deletion_px=float(influence),
                  minor_px=float(s[1]/np.sqrt(n)), vertical_px=float(np.median(abs(v))),
                  residual_px=float(np.median(abs(x-shift))),
                  improved=int((gain > 0.).sum()),
                  min_gain_px=float(min(np.median(gain[k]) for k in checks)))
    return report


def supported(report, shift, faces, train=False):
    n = report["n"]
    need(n >= (4 if train else 3), "sparse_interior")
    need(len(report["faces"]) == 3 and sum(report["faces"]) == n
         and all(0 <= k <= n for k in report["faces"]), "invalid_sites")
    need(all(a < 2 or b >= 1 for a, b in zip(faces, report["faces"], strict=True)),
         "lost_surface")
    need(report["minor_px"] >= 6., "collinear_sites")
    need(report["vertical_px"] <= .5, "vertical_conflict")
    need(report["residual_px"] <= .30, "incoherent_disparity")
    need(shift*report["shift_px"] > 0. and 2*report["improved"] > n
         and report["min_gain_px"] > 0., "inconsistent_scale")
    if train:
        need(report["shift_px"] == shift and abs(shift) >= max(1./64., 3.*report["deletion_px"]),
             "sensitive_scale")


def factor(dc, shift):
    need(dc > 2. and abs(shift) <= min(.60, .05*dc), "outside_scale")
    need(abs(shift) >= 1./64., "no_measurable_change")
    return 1./(1.+shift/dc)


def estimate(surface, frames, matcher, info):
    # The original accepted hull is conditional on all eight exposures.
    # Only the new scale and corner matches have the 4 + 2 + 2 split.
    info.update(blocks=[{}], dc=surface.dc)
    first = info["blocks"][0]
    all_sites = surface.observe(frames[:4], matcher, first)
    eligible = independent_indices(all_sites)
    training = all_sites.take(eligible)
    x = training.displacement
    first["distinct"] = len(x)
    first["by_face"] = np.bincount(training.axis, minlength=3).tolist()
    need(len(x) >= 4, "sparse_interior")
    shift = float(np.median(x))
    first["check"] = test = statistics(training, shift)
    scale = factor(surface.dc, shift)
    supported(test, shift, test["faces"], train=True)
    repeats = []
    for offset in (4, 6):
        block = {}
        info["blocks"].append(block)
        fresh = surface.observe(frames[offset:offset+2], matcher, block)
        block["check"] = statistics(fresh.take(independent_indices(fresh)), shift)
        ids, cycles = redetected(all_sites, eligible, fresh, matcher)
        block["cycles"] = statistics(cycles, shift)
        supported(block["check"], shift, test["faces"])
        supported(block["cycles"], shift, test["faces"])
        repeats.append((ids, cycles, block))
    # Both checks must see the SAME non-collinear set in both eyes. Even
    # two separately convincing but disjoint re-detections cannot qualify.
    common = np.intersect1d(repeats[0][0], repeats[1][0])
    info["repeated"] = len(common)
    need(len(common) >= 3, "lost_common_sites")
    for ids, cycles, block in repeats:
        block["common"] = statistics(cycles.take(np.isin(ids, common)), shift)
        supported(block["common"], shift, test["faces"])
    return scale


def proposal(geom, scale):
    """Use the observed floor only as a veto. Do not force contact."""
    before = geom.points
    changed = geom.middle+scale*(before-geom.middle)
    cam = geom.cam
    need(abs(np.log(scale)) <= np.log(1.08)
         and np.array_equal(lines.facing(before, cam), lines.facing(changed, cam)), "changed_face")
    delta = lines.projection(changed, cam)-lines.projection(before, cam)
    need(abs(delta.mean(0)).max() <= 1.e-6 and np.linalg.norm(delta, axis=2).max() <= 4.,
         "changed_midpoint_projection")
    need((abs(delta[0, :, 0]-delta[1, :, 0]) <= .75).all(), "outside_native_tube")
    gap = geom.midpoint_height-scale*geom.bottom_depth
    need(abs(gap) <= max(abs(geom.midpoint_height-geom.bottom_depth), 2.*geom.sigma)
         and abs((changed[::2]-geom.middle)@geom.n+scale*geom.bottom_depth).max() <= 2.*geom.sigma,
         "original_floor_conflict")
    return measure.geometry(scale*geom.size, changed, cam)
