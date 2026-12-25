"""Fit the front, upper fold and rear outline as one metric cuboid.

Let d(x) be gravity-aligned disparity of the front face. At any image
column the three parallel lines have y = level * d(x) / B. For the rear
outline the level is reduced by D/(D+W), where D is normal distance to
the front wall. The ratio recovers thickness without a size prior.
"""
from dataclasses import dataclass
import numpy as np
from scipy.optimize import least_squares
from . import field_face as face, field_edges, field_corner, field_support, field_rim
from . import measure
from .panels import need


@dataclass(frozen=True)
class Model:
    plane: face.Plane
    foot: float
    fold: float
    rear: float

    def geometry(self, chart):
        normal, distance = self.plane.axes(chart)
        l, r = self.plane.ends(chart)
        need(0. < self.rear < self.fold < self.foot, "crossed_horizontal_edges")
        thickness = distance*(self.fold/self.rear-1.)
        return l, r, thickness*normal

    def box(self, chart):
        l, r, direction = self.geometry(chart)
        basis = np.stack((chart.u, chart.t))
        origin = l@basis-self.foot*chart.n
        height = self.foot-self.fold
        axes = np.stack([height*chart.n, (r-l)@basis, direction@basis])
        bits = np.column_stack([(np.arange(8) & step) > 0 for step in (1, 2, 4)])
        corners = origin+bits@axes
        return measure.geometry([np.linalg.norm(r-l), np.linalg.norm(direction), height],
                                corners, chart.cam)

    def interval(self, chart, back):
        if not back:
            return self.plane.left, self.plane.right
        l, r, step = self.geometry(chart)
        return tuple(chart.F*v[0]/v[1] for v in (l+step, r+step))


def level_y(chart, model, level, col, index, shear):
    """Endpoints of a linear common fold deviation about the average top.

    Front and rear share the same deviation in mm. This single antisymmetric
    nuisance term cannot change either mean height or the rigid output axes.
    """
    if index == 0:
        return level*model.plane.at(col)/chart.B
    ends = np.asarray(model.interval(chart, index == 2))
    scale = 1. if index == 1 else model.rear/model.fold
    y = (level+np.array([-.5, .5])*scale*shear)*model.plane.at(ends)/chart.B
    return y[0]+(y[1]-y[0])*(col-ends[0])/(ends[1]-ends[0])


def trace(chart, eyes, model, level, index, shear):
    """Observe a horizontal at its own depth in both original rectified images."""
    back = index == 2
    left, right = model.interval(chart, back)
    need(right-left > 32., "short_horizontal")
    t = np.linspace(left, right, 121)[8:-8]
    a = model.plane.at(t)
    actual = a*model.rear/model.fold if back else a
    y = level_y(chart, model, level, t, index, shear)
    l, r = [field_edges.offsets(chart, im, i, t, y, actual) for i, im in enumerate(eyes)]
    ok = l[2] & r[2] & (l[1] == r[1]) & (abs(l[0]-r[0]) < 1.2)
    need(ok.mean() > .45 and np.ptp(t[ok]) > .55*(right-left), "unpaired_horizontal")
    idx = np.flatnonzero(ok)[::3]
    return t[idx], y[idx]+.5*(l[0][idx]+r[0][idx]), float(ok.mean())


def observations(chart, cloud, model):
    """Use independent occupied strips, never a whole unbounded point cloud."""
    x, y, a = cloud.x, cloud.y, cloud.a
    line = model.plane
    est = line.at(x)
    fraction = (chart.B*y/np.maximum(est, .01)-model.fold)/(model.foot-model.fold)
    good = ((x > line.left+2.5) & (x < line.right-2.5) & (fraction > .1)
            & (fraction < .9) & (abs(est-a) < 1.2))
    x, a = x[good], a[good]
    idx = np.floor(x/5.).astype(int)
    rows = []
    for k in np.unique(idx):
        hit = idx == k
        if hit.sum() >= 6:
            rows.append([np.median(x[hit]), np.median(a[hit])])
    need(len(rows) >= 3, "no_native_front")
    x, a = np.asarray(rows).T
    need(np.ptp(x) > .5*(line.right-line.left), "partial_native_front")
    return x, a


def fit(chart, eyes, cloud, model):
    """Fit raw disparity and independently localized edges with robust residuals."""
    x, depth = observations(chart, cloud, model)
    line = model.plane
    initial = np.array([line.at(line.left), line.at(line.right),
                        model.foot, model.fold, model.rear, 0.])
    span = np.array([1.3, 1.3, *([4.5*chart.B/np.mean(initial[:2])]*3),
                     min(10., .04*(model.foot-model.fold))])

    def params(z):
        slope = (z[1]-z[0])/(line.right-line.left)
        plane = face.Plane(slope, z[0]-line.left*slope, line.left, line.right,
                           line.height, line.votes)
        return Model(plane, *z[2:5])

    def losses(z):
        obj = params(z)
        q = (obj.plane.at(x)-depth)/.19
        y = [(level_y(chart, obj, z[j+2], col, j, z[5])-obs)/.7
             for j, (col, obs, _) in enumerate(observed)]
        # The support plane is a soft constraint on the projected contact,
        # not a replacement for the independent, observed bottom line.
        return np.concatenate([q, *y, [(obj.foot-chart.h)/4., z[5]/3.],
                               (z[:2]-initial[:2])/.55])

    z = initial
    for _ in range(2):
        body = params(z)
        observed = [trace(chart, eyes, body, level, j, z[5]) for j, level in enumerate(z[2:5])]
        solution = least_squares(losses, z, bounds=(initial-span, initial+span),
                                 loss="soft_l1", max_nfev=55)
        need(solution.success and not solution.active_mask.any(), "unstable_wall")
        z = solution.x
    result = params(z)
    med = float(np.median(abs(result.plane.at(x)-depth)))
    need(med < .4, "weak_wall_fit")
    err = [float(np.median(abs(level_y(chart, result, z[j+2], col, j, z[5])-obs)))
           for j, (col, obs, _) in enumerate(observed)]
    need(max(err) < 1., "misaligned_horizontals")
    need(abs(chart.h-result.foot) < .04*chart.h, "lost_contact")
    return result, dict(columns=len(x), native_median_px=med, line_median_px=err,
                        line_support=[v[2] for v in observed],
                        contact_delta_mm=float(chart.h-result.foot), fold_span_mm=float(z[5]))


def overrun(chart, cloud, model):
    """Reject printing mistaken for the back edge of a continuous top face.

    Look just beyond its projection. Restrict the test to the same strip
    and plausible connected extension, not unrelated distant scenery.
    """
    l, r, direction = model.geometry(chart)
    width, length = np.linalg.norm(direction), np.linalg.norm(r-l)
    xy = np.column_stack([cloud.x, np.full(len(cloud.x), chart.F)])*(chart.B/cloud.a)[:, None]
    cross = (xy-l)@((r-l)/length)
    along = (xy-l)@(direction/width)
    err = abs(cloud.a-cloud.y*chart.B/model.fold)
    near = (cross > .07*length) & (cross < .93*length) & (along > 0.)
    on = near & (err < .65) & (along < 3.*width)
    diff = (model.rear*model.plane.at(cloud.x))/chart.B-cloud.y
    beyond = int((on & (diff > 2.)).sum())
    support = int((on & (diff <= 2.)).sum())
    need(support >= 12, "no_native_lid")
    need(beyond < max(10, .18*support), "lid_continues")
    return dict(lid_native=support, lid_past_rear=beyond)


def support(chart, cloud, model):
    """Test the projected front plus an independently observed upper surface.

    Every point comes from a native Q6 sample with support in both disjoint
    time halves. A weak or very narrow top stays visible in the diagnostics.
    """
    plane = model.plane
    x, y, a = cloud.x, cloud.y, cloud.a
    pred = plane.at(x)
    unit = (y*chart.B/np.maximum(pred, .01)-model.fold)/(model.foot-model.fold)
    front = ((x > plane.left+3.) & (x < plane.right-3.) & (unit > .12) & (unit < .88))
    hit = front & (abs(a-pred) < .75)
    need(hit.sum() >= 48 and hit.sum() > .6*front.sum(), "native_front_conflict")
    need(np.ptp(x[hit]) > .56*(plane.right-plane.left), "short_native_front")
    # Projected top, not all disparity points that happen to share its footprint.
    left, right = model.interval(chart, True)
    polygon = np.array([[plane.left, model.fold*plane.at(plane.left)/chart.B],
                        [plane.right, model.fold*plane.at(plane.right)/chart.B],
                        [right, model.rear*plane.at(right)/chart.B],
                        [left, model.rear*plane.at(left)/chart.B]])
    upper = np.ones(len(x), bool)
    for start, end in zip(polygon, np.roll(polygon, -1, axis=0)):
        dx, dy = end-start
        upper &= (dx*(y-start[1])-dy*(x-start[0])) < -np.hypot(dx, dy)
    roof = upper & (abs(a-y*chart.B/model.fold) < .9)
    need(roof.sum() >= 12, "no_native_top_patch")
    return dict(front_count=int(front.sum()), front_inliers=int(hit.sum()),
                front_median_px=float(np.median(abs(a[front]-pred[front]))),
                upper_count=int(upper.sum()), upper_inliers=int(roof.sum()),
                upper_coverage=float(np.ptp(x[roof])/np.ptp(polygon[:, 0])))


def hypotheses(chart, eyes, cloud, initial):
    plane, borders = face.sides(chart, eyes, initial)
    peaks = face.horizontals(chart, eyes, plane)
    contacts = [z for z in peaks if abs(z[0]) < .09*plane.height and z[1] > 1.5]
    folds = [z for z in peaks if abs(z[0]/plane.height-1.) < .14 and z[1] > 1.5]
    need(folds and contacts, "no_bottom_and_fold")
    h, score = folds[0]
    foot = chart.h-contacts[0][0]
    for t, strength in peaks:
        # Six chart pixels of visible top are needed to separate the edges.
        if strength <= 1.5 or (t-h)*plane.intercept < 6.*chart.B:
            continue
        try:
            seed = Model(plane, foot, chart.h-h, chart.h-t)
            result, fit_proof = fit(chart, eyes, cloud, seed)
            box = result.box(chart)
            extent = overrun(chart, cloud, result)
            points = support(chart, cloud, result)
            strength_3 = min(strength, contacts[0][1], score)
            # Compare only geometric and optical witnesses, never nominal dimensions.
            quality = (min(fit_proof["line_support"])*np.sqrt(strength_3)
                       / (1.+max(fit_proof["line_median_px"])+points["front_median_px"]))
            proof = dict(fit=fit_proof, native=points, extent=extent,
                         score=float(quality), verticals=borders)
            yield box, proof
        except measure.NUMERIC:
            continue


def choose(results):
    need(results, "no_supported_rear_outline")
    ordered = sorted(results, key=lambda z: z[1]["score"], reverse=True)
    box, proof = ordered[0]
    for other, report in ordered[1:]:
        if report["score"] < .80*proof["score"]:
            break
        disagreement = np.max(abs(np.asarray(other["dims"])/box["dims"]-1.))
        gap = np.linalg.norm(np.asarray(other["xyz"])-box["xyz"])
        need(disagreement < .06 and gap < .03*box["rig_range_mm"], "competing_lid_fits")
    return box, dict(proof, hypotheses=len(results))


def solve(frames, cam):
    table, _, _ = field_support.estimate(frames, cam)
    chart = field_corner.Chart(table, cam)
    eyes = field_rim.data8(frames)[:2]
    cloud = face.elevated(frames, chart)
    proposals = []
    for plane in face.planes(chart, cloud):
        try:
            proposals.extend(hypotheses(chart, eyes, cloud, plane))
        except measure.NUMERIC:
            continue
    return choose(proposals)
