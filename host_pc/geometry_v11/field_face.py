"""Find a wide upright patch from unmodified native Q6 without an empty scene.

Search in the gravity-aligned image. The adjusted disparity a of a vertical
wall is linear in the virtual x coordinate. Keep separate local modes so
a background return cannot set the average depth of a white carton.
"""
from dataclasses import dataclass
import numpy as np
from . import field_corner as wall, field_edges as edges
from .panels import need


def elevated(frames, chart):
    q, valid = wall.observed(frames)
    v, u = np.nonzero(valid)
    need(len(u) >= 64, "no_stable_samples")
    x, y, a = chart.chart(np.column_stack((u, v)), q[v, u]/64.)
    rise = chart.h*a/chart.B-y
    # A visible top needs positive elevation and must be below the camera.
    keep = (rise > 7.) & (y > 0.) & (a > 0.)
    return wall.Cloud(x, y, a, rise).select(keep)


def modes(cloud):
    """At most three depth modes per 8 px strip, with genuine vertical extent."""
    x, y, a, rise = cloud.x, cloud.y, cloud.a, cloud.rise
    strip = np.floor(x/8.).astype(int)
    order = np.argsort(strip, kind="stable")
    groups = np.split(order, np.flatnonzero(np.diff(strip[order]))+1)
    rows = []
    for ids in groups:
        if len(ids) < 16:
            continue
        quant = np.rint(a[ids]/.18).astype(int)
        # Retain each mode independently. No averaging across occlusions.
        hist = np.bincount(quant)
        density = np.convolve(hist, [1., 2., 1.])[1:-1]
        chosen = []
        for k in np.argsort(-density):
            if density[k] < 25 or len(chosen) == 3:
                break
            if any(abs(k-old) < 4 for old in chosen):
                continue
            hit = ids[abs(quant-k) <= 2]
            if len(hit) < 16:
                continue
            low, high = np.percentile(y[hit], [5, 95])
            if high-low < 20.:
                continue
            footprint = np.median(rise[hit]+y[hit])
            if high < .7*footprint or np.percentile(rise[hit], 20) > .4*footprint:
                continue
            chosen.append(k)
            rows.append([x[hit].mean(), np.median(a[hit]), low, high,
                         len(hit), np.percentile(rise[hit], 95)])
    need(len(rows) >= 3, "no_repeated_uprights")
    return np.asarray(rows).T


@dataclass(frozen=True)
class Plane:
    slope: float
    intercept: float
    left: float
    right: float
    height: float
    votes: float

    def at(self, x):
        return self.intercept+x*self.slope

    def axes(self, chart):
        normal = np.array([chart.F*self.slope, self.intercept])
        magnitude = np.linalg.norm(normal)
        need(magnitude > 0. and self.intercept > 0., "invalid_wall")
        return normal/magnitude, chart.F*chart.B/magnitude

    def ends(self, chart):
        x = np.array([self.left, self.right])
        a = self.at(x)
        need(self.right > self.left and min(a) > 0., "grazing_wall")
        return np.column_stack([x, np.full(2, chart.F)])*(chart.B/a)[:, None]


def planes(chart, cloud):
    """A deterministic two-column consensus in angle, depth and approximate rise."""
    x, d, low, high, count, rise = modes(cloud)
    height = rise*chart.B/d
    i, j = np.where(x[:, None]+60. < x)
    m = (d[i]-d[j])/(x[i]-x[j])
    b = d[i]-m*x[i]
    keep = ((b > 0.) & (abs(m)*chart.F < 1.05*b)
            & (abs(np.log(height[i]/height[j])) < .28))
    slopes, intercepts = m[keep], b[keep]
    heights = .5*(height[i]+height[j])[keep]
    mass = np.sqrt(np.minimum(count, 180.)*np.minimum(high-low, 180.))
    votes = np.zeros(len(slopes))
    for start in range(0, len(slopes), 512):
        sub = slice(start, start+512)
        err = abs(slopes[sub, None]*x+intercepts[sub, None]-d)
        gate = abs(np.log(height/heights[sub, None])) < .33
        votes[sub] = (np.maximum(0., 1.-(err/.37)**2)**2*mass*gate).sum(1)
    solutions = []

    def distinct(line):
        return all(150.*abs(other.slope-line[0])+abs(other.intercept-line[1]) >= .65
                   for other in solutions)

    for idx in np.argsort(-votes):
        if votes[idx] < 180. or len(solutions) >= 7:
            break
        line = np.array([slopes[idx], intercepts[idx]])
        if not distinct(line):
            continue
        h = heights[idx]
        for _ in range(4):
            good = (abs(np.polyval(line, x)-d) < .30) & (abs(np.log(height/h)) < .32)
            if good.sum() < 3 or np.ptp(x[good]) < 55.:
                break
            h = np.median(height[good])
            line = np.polyfit(x[good], d[good], 1, w=np.minimum(count[good], 160.)**.25)
        else:
            if not distinct(line) or line[1] <= 0.:
                continue
            lo, hi = np.percentile(x[good], [2, 98])
            solutions.append(Plane(*line, lo, hi, h, float(votes[idx])))
    need(solutions, "no_upright_consensus")
    return solutions


def sides(chart, eyes, plane):
    """Subpixel edges of the measured wall, possibly one crease and one outline."""
    span = max(18., (plane.right-plane.left)*.18)
    strong = []
    for side, x in zip((-1, 1), (plane.left, plane.right)):
        a = plane.at(x)
        need(a > 0., "grazing_wall")
        opts = edges.vertical(chart, eyes, None, x, a, span, a*plane.height/chart.B, side)
        need(opts, "missing_wall_border")
        need(len(opts) == 1 or opts[1][1] < .86*opts[0][1], "ambiguous_wall_border")
        strong.append(opts[0])
    left, right = (item[0] for item in strong)
    need(right-left > 48., "short_front")
    refined = Plane(plane.slope, plane.intercept, left, right, plane.height, plane.votes)
    return refined, [float(v) for _, v in strong]


def horizontals(chart, eyes, plane):
    """Scan rows in units of apparent height on the *front* wall.

    A rear edge proposal is evaluated again at its true disparity by the
    lid solver. This scan only finds candidates, including printing.
    """
    x = np.linspace(plane.left, plane.right, 96)[9:-9]
    a = plane.at(x)
    need(min(a) > 0., "grazing_wall")
    scale = chart.B/np.mean(a)
    h = plane.height
    steps = np.arange(-.18*h, min(.96*chart.h, 1.9*h), .45*scale)
    need(12 < len(steps) < 4000, "insufficient_wall_height")
    grid = (chart.h-steps[:, None])*a/chart.B
    response = []
    for eye, im in enumerate(eyes):
        below, b = chart.sample(im, x, grid+1.6, a, eye)
        above, t = chart.sample(im, x, grid-1.6, a, eye)
        response.append((below-above)*(b & t))
    delta = np.asarray(response)
    # Require agreement on the sign, not just on gradient magnitude.
    score = np.maximum.reduce([np.sqrt(np.clip(sign*delta, 0., 35.).min(0)).mean(1)
                               for sign in (-1, 1)])
    peaks = edges.peak_list(score, steps, score > .88, 2.1*scale, 15)
    return peaks
