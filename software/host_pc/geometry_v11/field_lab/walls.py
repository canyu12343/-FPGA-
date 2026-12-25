"""Two observed walls with a free local contact level and signed top level."""
import numpy as np
from scipy.optimize import least_squares
from .. import field_corner as wall, field_solve, field_edges
from ..panels import need
from . import silhouette, background


def initial(chart, eyes, cloud, columns, rise, lights, height):
    guess, _ = wall.fit(columns, chart.F)
    h, roof = silhouette.upper(chart, eyes, lights, guess, height)
    if h >= chart.h:
        # A vertical on a distant wall can look stronger than the carton.
        # Localize the ends from the span of the observed upper contour.
        span = silhouette.horizontal_limits(chart, eyes, lights, guess, h)
        ends = [silhouette.upper_vertical(chart, eyes, guess, h, v) for v in span]
        left, right = [item[0] for item in ends]
        inside = (columns[0] > left+2.) & (columns[0] < right-2.)
        interim, _ = wall.fit(columns[:, inside], chart.F)
        shape, residual = wall.fit(columns, chart.F, (left, interim.middle, right))
        anchor = max(1., .025*(right-left))
        method = "front_outline"
    else:
        edges = field_edges.borders(chart, cloud, guess, rise, eyes, lights)
        need(all(len(o) == 1 or o[1][1] < .85*o[0][1] for o in edges), "ambiguous_upright")
        shape, residual = wall.fit(columns, chart.F, [o[0][0] for o in edges])
        anchor = 1.
        method = "rear_outline"
    h, roof = silhouette.upper(chart, eyes, lights, shape, height)
    need((h >= chart.h) == (method == "front_outline"), "unstable_visibility")
    return shape, h, anchor, dict(contour=method, initial_px=float(residual), roof_score=roof)


def fit(chart, eyes, columns, profile, height, anchor):
    # Fit actual horizontal levels relative to the camera. A small local
    # contact displacement affects the projection in proportion to disparity.
    x, d, scatter = columns
    inside = (x > profile.left+2.) & (x < profile.right-2.)
    x, d, scatter = x[inside], d[inside], scatter[inside]
    sigma = np.hypot(.09, .45*scatter)
    f, b = chart.F, chart.B
    initial = np.array([profile.middle, profile.peak, profile.angle, chart.h, chart.h-height])
    span = [min(3.*anchor+1., .09*(profile.right-profile.left)), .32, .22,
            .045*chart.h, min(40., height*.25)]
    lo, hi = initial-span, initial+span
    lo[0], hi[0] = max(lo[0], profile.left+8.), min(hi[0], profile.right-8.)
    lo[2] = max(lo[2], .04-np.arctan2(profile.left, f))
    hi[2] = min(hi[2], 1.53-np.arctan2(profile.right, f))
    if initial[4] > 0.:
        lo[4] = max(lo[4], 0.)
    else:
        hi[4] = min(hi[4], 0.)
    need(np.all(lo < initial) and np.all(hi > initial), "weak_initial_corner")

    def shape(t):
        return wall.Profile(profile.left, t[0], profile.right, t[1], t[2])

    def residual(t):
        current = shape(t)
        lower = current.at(foot_x, f)*t[3]/b
        upper = silhouette.depth(chart, current, upper_x, t[4] > 0.)*t[4]/b
        return np.r_[(current.at(x, f)-d)/sigma, (lower-foot_y)/.63, (upper-upper_y)/.9,
                     (t[0]-profile.middle)/anchor, (t[3]-chart.h)/3.]

    z = initial
    for _ in range(2):
        cur = shape(z)
        foot_x, foot_y = silhouette.paired_trace(chart, eyes, cur, z[3], z[4], False)
        upper_x, upper_y = silhouette.paired_trace(chart, eyes, cur, z[3], z[4], True)
        solved = least_squares(residual, z, loss="soft_l1", bounds=(lo, hi), max_nfev=60)
        need(solved.success and not solved.active_mask.any(), "unstable_corner")
        z = solved.x
    cur = shape(z)
    residuals = solved.fun
    bottom = residuals[len(x):len(x)+len(foot_x)]*.63
    top = residuals[len(x)+len(foot_x):-2]*.90
    foot_med, top_med = np.median(abs(bottom)), np.median(abs(top))
    need(max(foot_med, top_med) < 1., "misregistered_contour")
    err = abs(cur.at(x, f)-d)
    for part in (x < cur.middle, x >= cur.middle):
        need(part.sum() >= 3 and np.median(err[part]) < .25, "contradictory_face_depth")
    # Preserve the fitted floor normal. The box rests at the measured
    # contact level, with no edit to the input chart or calibration.
    local = wall.Chart((chart.n, z[3]), chart.cam)
    return local.box(cur, z[3]-z[4]), dict(
        native_median_px=float(np.median(err)), columns=len(x),
        foot_median_px=float(foot_med), upper_median_px=float(top_med),
        contact_delta_mm=float(z[3]-chart.h), middle_delta_px=float(z[0]-initial[0]),
        points_bottom=len(bottom), points_upper=len(top), verticals=cur.edges.tolist())


def solve(chart, support, frames, eyes, backgrounds):
    match = background.best_reference(backgrounds, eyes, chart, support)
    cloud, estimate = background.surface(chart, frames, eyes, match)
    columns, rise = wall.columns(cloud)
    profile, h, anchor, proof = initial(chart, eyes, cloud, columns, rise, match.lights, estimate)
    box, fit_proof = fit(chart, eyes, columns, profile, h, anchor)
    parts = field_solve.witness(box["corners"], frames, chart.cam)
    return box, dict(proof, fit=fit_proof, observations=parts, alignment=match.proof)
