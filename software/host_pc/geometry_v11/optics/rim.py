"""Same three measured horizontals, with analytical derivatives.

The model estimates the disparity at both front endpoints, three apparent
levels and one shear in millimetres. A projection onto the in-plane tangent
is invariant under translation along the wall normal. It lets the rear
edge use the same shear without differentiating a perspective warp.
"""
from dataclasses import replace
import numpy as np
from scipy.optimize import least_squares
from .. import field_face, field_lid as lid, measure
from ..field_lab import top, rim
from ..panels import need


class Residual:
    def __init__(self, chart, line, strips, observed, initial):
        self.chart = chart
        self.ends = np.array([line.left, line.right])
        span = line.right-line.left
        self.dm = np.array([-1./span, 1./span])
        self.db = np.array([line.right/span, -line.left/span])
        self.last = self.pair = None

        def interpolate(x):
            t = (x-line.left)/span
            return np.column_stack((1.-t,t))

        self.x = interpolate(strips[0])/.19
        self.q = strips[1]/.19
        self.observed = np.concatenate([s[1] for s in observed])
        self.map = interpolate(np.concatenate([s[0] for s in observed]))
        self.shear = self.map*[-.5,.5]
        self.level = np.repeat([2,3,4],[len(s[0]) for s in observed])
        self.rear = self.level==4
        self.shear[self.level==2] = 0.
        self.initial = initial
        self.range = np.arange(len(self.map))+len(self.x)
        self.base = np.zeros((len(self.x)+len(self.map)+4,6))
        self.base[:len(self.x),:2] = self.x
        self.base[-4:, [2,5,0,1]] = np.diag([.25, 1./3., 1./.55, 1./.55])

    def value(self,z):
        if self.last is not None and np.array_equal(z,self.last):
            return self.pair
        l, r, contact, upper, rear, shear = z
        d = z[:2]
        need(0.<rear<upper<contact and min(l,r)>0., "crossed_horizontal_edges")
        # S = B^-1 * (intercept, -F*slope) dot (X,Z), fixed along the normal.
        m,b = self.dm@d, self.db@d
        need(b>0., "invalid_wall")
        f2 = self.chart.F**2
        s = (b*self.ends-f2*m)/d
        ds = (self.ends[:,None]*self.db-f2*self.dm-np.diag(s))/d[:,None]
        span = s[1]-s[0]
        need(span>1.e-10, "grazing_wall")
        center = .5*sum(s)/span
        dc = ((.5+center)*ds[0]+(.5-center)*ds[1])/span
        r = rear/upper
        a = self.map@d
        w = self.shear@d
        # The first term uses front endpoints. At the rear the projected
        # disparity is r*a and the lateral centre is displaced accordingly.
        back = self.rear
        w[back] += a[back]*(1.-r)*center
        y = (a*z[self.level]+shear*w)/self.chart.B
        inv = 1./(.7*self.chart.B)
        jac = self.base.copy()
        jac[self.range,self.level] = a*inv
        jt = jac[len(self.x):-4]
        jt[:,5] = w*inv
        jt[:,:2] = (self.map*z[self.level,None]+self.shear*shear)*inv
        jt[back,:2] += ((1.-r)*shear*inv)*(self.map[back]*center+a[back,None]*dc)
        k = a[back]*shear*inv*center/upper
        jt[back,3] += r*k
        jt[back,4] -= k
        right = [(contact-self.chart.h)/4., shear/3., (l-self.initial[0])/.55,
                 (z[1]-self.initial[1])/.55]
        value = np.concatenate((self.x@d-self.q, (y-self.observed)/.7, right))
        self.last = z.copy()
        self.pair = value,jac
        return value,jac


def fit(chart, eyes, seed, strips, first, *, probes=None):
    """Fit vertical disparity, contact and level ratio with shared top shear."""
    scan = rim if probes is None else probes
    x, depth = strips
    line = seed.plane
    initial = np.array([line.at(line.left), line.at(line.right),
                        seed.foot, seed.fold, seed.rear, 0.])
    span = np.array([1.3, 1.3, *([4.5*chart.B/np.mean(initial[:2])]*3),
                     min(10., .04*(seed.foot-seed.fold))])

    def model(z):
        slope = (z[1]-z[0])/(line.right-line.left)
        plane = replace(line, slope=slope, intercept=z[0]-line.left*slope)
        return lid.Model(plane, *z[2:5])

    def offsets(z):
        body = model(z)
        return [lid.level_y(chart, body, z[j+2], row[0], j, z[5])-row[1]
                for j, row in enumerate(observed)]

    z = initial
    for turn in range(2):
        body = model(z)
        observed = (list(first)+[scan.trace(chart, eyes, body, z[4], 2, z[5])] if turn==0 else
                    [scan.trace(chart, eyes, body, lev, j, z[5]) for j, lev in enumerate(z[2:5])])
        lin = Residual(chart, line, strips, observed, initial)
        solved = least_squares(lambda p: lin.value(p)[0].copy(), z,
                               jac=lambda p: lin.value(p)[1].copy(),
                               bounds=(initial-span, initial+span), loss="soft_l1", max_nfev=55)
        need(solved.success and not solved.active_mask.any(), "unstable_wall")
        z = solved.x
    body = model(z)
    med = float(np.median(abs(body.plane.at(x)-depth)))
    err = [float(np.median(abs(e))) for e in offsets(z)]
    need(med < .4, "weak_wall_fit")
    need(max(err) < 1., "misaligned_horizontals")
    need(abs(chart.h-body.foot) < .04*chart.h, "lost_contact")
    return body, dict(columns=len(x), native_median_px=med, line_median_px=err,
                      line_support=[row[2] for row in observed],
                      stripe_vetoes=[row[3] for row in observed],
                      contact_delta_mm=float(chart.h-body.foot), fold_span_mm=float(z[5]))


def hypotheses(chart, eyes, cloud, plane, borders, observation, *, probes=None):
    # The optional provider only collects the measured profiles. Keep the
    # same hypotheses, fit, support checks and scoring for both paths.
    face = field_face if probes is None else probes
    front = lid if probes is None else probes
    scan = rim if probes is None else probes
    ends_probe = top if probes is None else probes
    peaks = face.horizontals(chart, eyes, plane)
    h = plane.height
    contacts = [(v, s) for v, s in peaks if abs(v) < .09*h and s > 1.5]
    folds = [(v, s) for v, s in peaks if .75*h < v < 1.32*h and s > 1.5]
    need(folds and contacts, "no_bottom_and_fold")
    # When the shadow edge and contact have comparable contrast, only the
    # contact is expected to lie in the measured support plane.
    strong = [(v, s) for v, s in contacts if s >= .65*contacts[0][1]]
    contact, base = min(strong, key=lambda row: abs(row[0]))
    fold, fold_score = folds[0]
    front_edge = chart.h-fold
    foot = chart.h-contact
    base_model = lid.Model(plane, foot, front_edge, 0.)
    top.extent(chart, cloud, base_model)
    # A proposed rear edge cannot affect either contact or front evidence.
    strips = front.observations(chart, cloud, base_model)
    first = [scan.trace(chart, eyes, base_model, y, j, 0.) for j,y in enumerate((foot,front_edge))]
    for rear, score in rim.rear_candidates(chart, eyes, plane, front_edge):
        try:
            seed = lid.Model(plane, foot, front_edge, rear)
            candidate, proof = fit(chart, eyes, seed, strips, first, probes=probes)
            native = lid.support(chart, cloud, candidate)
            far = lid.overrun(chart, cloud, candidate)
            lateral = top.extent(chart, cloud, candidate)
            box = candidate.box(chart)
            ends = ends_probe.terminated(chart, eyes, candidate)
            rear_support = top.roof_patch(chart, observation, box)
        except measure.NUMERIC:
            continue
        evidence = min(proof["line_support"])*np.sqrt(min(base, fold_score, score))
        quality = evidence/(1.+max(proof["line_median_px"])+native["front_median_px"])
        yield box, dict(fit=proof, native=native, extent=far, lateral=lateral,
                        terminations=ends, rear_support=rear_support,
                        score=float(quality), verticals=borders)
