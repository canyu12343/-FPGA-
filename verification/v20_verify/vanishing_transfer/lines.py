"""Conditional observability of one additive disparity error. NumPy only.

Coordinates are original rectified left pixels, never normalized rays. Neither
measurements nor calibration are modified. See THEORY.md for the noise model.
"""
from collections import Counter, defaultdict
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True, eq=False)
class Plane:
    coeff: np.ndarray  # [a,b,c], optical uL-uR-d_cx = a*uL+b*vL+c (pixels)
    xy: np.ndarray     # N x 2 actual independent left sites, not a sampled mesh


@dataclass(frozen=True, eq=False)
class Link:
    i: int
    j: int
    first: Plane
    second: Plane
    H: np.ndarray      # second_left ~ H @ first_left, full pixel coordinates


class _Fail(ValueError):
    pass


def _need(test, reason):
    if not test:
        raise _Fail(reason)


def _hom(x):
    return np.column_stack((x, np.ones(len(x))))


def _support(plane):
    m = np.asarray(plane.coeff, dtype=float)
    x = np.asarray(plane.xy, dtype=float)
    _need(m.shape == (3,) and x.ndim == 2 and x.shape[1] == 2 and
          np.isfinite(m).all() and np.isfinite(x).all(), "bad_plane")
    _need(len(x) >= 3, "few_sites")
    unique = np.unique(x, axis=0)
    _need(len(unique) == len(x), "repeated_site")
    # One independent observation at most per 7x7 cell. Use an actual site.
    _, label = np.unique(np.floor(unique/7.), axis=0, return_inverse=True)
    label = label.ravel()
    centers = np.stack([np.bincount(label, v) for v in unique.T], axis=1)
    centers /= np.bincount(label)[:, None]
    nearest = np.lexsort((((unique-centers[label])**2).sum(1), label))
    points = unique[nearest[np.r_[0, np.cumsum(np.bincount(label))[:-1]]]]
    _need(len(points) >= 3, "few_cells")
    _need(np.linalg.svd(points-points.mean(0), compute_uv=False)[-1] > 1.e-7, "line_only")
    _need((_hom(points)@m > 1.).all(), "unsafe_disparity_domain")
    return points, m


def _inside(points, support):
    # Convex support only. A vanishing line itself is usually far outside
    # the data. Compare finite predictions without extrapolating either fit.
    def turn(a, b, c):
        return (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])

    def chain(rows):
        result = []
        for p in rows:
            while len(result) >= 2 and turn(*result[-2:], p) <= 0.:
                result.pop()
            result.append(p)
        return result[:-1]

    x = support[np.lexsort(support.T[::-1])]
    hull = chain(x)+chain(x[::-1])
    keep = np.ones(len(points), bool)
    for a, b in zip(hull, hull[1:]+hull[:1]):
        keep &= turn(a, b, points.T) >= -1.e-7*np.linalg.norm(a-b)
    return keep


def _map(x, y, h):
    p = _hom(x)@h.T
    _need((p[:, 2] > 1.e-10).all(), "folded_transfer")
    q = p[:, :2]/p[:, 2:]
    keep = _inside(q, y)
    _need(keep.sum() >= 3, "few_common_sites")
    sample = x[keep]
    _need(np.linalg.svd(sample-sample.mean(0), compute_uv=False)[-1] > 1.e-7,
          "line_only_overlap")
    return sample, q[keep], np.log(p[keep, 2])


@dataclass
class _Edge:
    pair: tuple
    first: np.ndarray
    second: np.ndarray
    da: np.ndarray
    db: np.ndarray
    log_h: np.ndarray
    w: np.ndarray
    split: int
    inv_a: np.ndarray
    inv_b: np.ndarray
    mass: float = 1.

    def profile(self, bias):
        # log(lambda) is a free intercept. Both transfer directions are
        # expressed in the same orientation. H's arbitrary scale drops out.
        a, b = self.da-bias, self.db-bias
        ratio = np.log(a)-np.log(b)-self.log_h
        g = 1./b-1./a
        return ratio-(self.w@ratio), g-(self.w@g)

    def sensitivity(self, direction, bias):
        # Norms of the influence of the ORIGINAL plane sample errors.
        # Evaluating a plane at many mapped sites does not add observations.
        s = self.w*direction
        return (np.linalg.norm(self.inv_a.T@(self.first.T@(s/(self.da-bias)))),
                np.linalg.norm(self.inv_b.T@(self.second.T@(s/(self.db-bias)))))


def _prepare(links):
    _need(links, "no_links")
    edges, seen, visits = [], set(), defaultdict(set)
    for link in links:
        i, j = link.i, link.j
        _need(all(isinstance(k, (int, np.integer)) and k >= 0 for k in (i, j))
              and i != j, "bad_visits")
        x, m = _support(link.first)
        y, n = _support(link.second)
        # A second registration, reversed edge or relabelling of an identical
        # pair cannot be counted as a new pair of optical measurements.
        signature = frozenset((s.tobytes(), c.tobytes()) for s, c in ((x, m), (y, n)))
        _need(signature not in seen, "repeated_link")
        seen.add(signature)
        h = np.asarray(link.H, dtype=float)
        _need(h.shape == (3, 3) and np.isfinite(h).all(), "bad_transfer")
        scale = np.r_[x.mean(0), 1.]@h[2]
        _need(abs(scale) > 0., "singular_transfer")
        h = h/scale
        _need(np.linalg.det(h) > 0., "mirrored_or_singular")
        a, b, f = _map(x, y, h)
        d, c, r = _map(y, x, np.linalg.inv(h))
        first, second = _hom(np.vstack((a, c))), _hom(np.vstack((b, d)))
        da, db = first@m, second@n
        _need((da > 1.).all() and (db > 1.).all(), "unsafe_disparity_domain")
        # Equal mass per direction. Fixed first-order log variance at zero.
        w = 1./(da**-2+db**-2)
        w[:len(a)] /= 2.*w[:len(a)].sum()
        w[len(a):] /= 2.*w[len(a):].sum()
        edges.append(_Edge((i, j), first, second, da, db, np.r_[f, -r], w, len(a),
                           np.linalg.pinv(_hom(x)), np.linalg.pinv(_hom(y))))
        visits[i].add(j)
        visits[j].add(i)
    counts = Counter(tuple(sorted(e.pair)) for e in edges)
    for e in edges:
        e.mass = sum(1./len(visits[k]) for k in e.pair)/(len(visits)*counts[tuple(sorted(e.pair))])
    return edges, len(counts), len(visits)


def _minimum(edges):
    def objective(b):
        grad = info = loss = 0.
        for edge in edges:
            e, g = edge.profile(b)
            w = edge.mass*edge.w
            grad += (w*g)@e
            info += (w*g)@g
            loss += (w*e)@e
        return grad, info, loss

    grid = np.arange(-128, 129)/128.
    grad, info, loss = np.asarray([objective(b) for b in grid]).T
    _need(np.isfinite(grad+info+loss).all(), "nonfinite")
    _need(info.max() > 1.e-18 and np.ptp(loss) > 1.e-20, "rank")
    # Two exact solutions can be closer than one grid interval. At either
    # solution, the cross products between an anchor and every other site
    # vanish. Any nonzero quadratic must contain BOTH roots. Use the largest
    # quadratic coefficient and verify its roots against the full objective.
    strongest = 0.
    for edge in edges:
        a, b, h = edge.da, edge.db, np.exp(edge.log_h)
        j, k = np.argmax(h), np.argmin(h)
        if h[j]-h[k] > strongest:
            strongest = h[j]-h[k]
            polynomial = (strongest, h[k]*(a[j]+b[k])-h[j]*(a[k]+b[j]),
                          h[j]*a[k]*b[j]-h[k]*a[j]*b[k])
    if strongest > 1.e-12:
        roots = np.roots(polynomial)
        if (np.isreal(roots).all() and (abs(roots) <= 1.).all()
                and abs(roots[0]-roots[1]) > 1.e-7
                and all(objective(float(t.real))[2] < 1.e-20 for t in roots)):
            raise _Fail("multiple_minima")
    valleys = np.flatnonzero((grad[:-1] < 0.) & (grad[1:] >= 0.))
    _need(len(valleys) <= 1, "multiple_minima")
    _need(len(valleys) == 1 and grad[0] < 0. and grad[-1] > 0., "boundary")
    lo, hi = grid[valleys[0]:valleys[0]+2]
    for _ in range(44):
        mid = (lo+hi)*.5
        if objective(mid)[0] < 0.:
            lo = mid
        else:
            hi = mid
    return (lo+hi)*.5


def _estimate(edges, bias, noise):
    influence = Counter()
    information = mismatch = 0.
    for edge in edges:
        e, g = edge.profile(bias)
        information += edge.mass*((edge.w*g)@g)
        for k, s in zip(edge.pair, edge.sensitivity(g, bias)):
            influence[k] += edge.mass*s
        # Stress a discrepancy in its own residual direction. This catches
        # incompatible slopes even if the bias derivatives cancel globally.
        err = (edge.w*e)@e
        if err > 1.e-20:
            sigma = noise*np.hypot(*edge.sensitivity(e, bias))
            mismatch = max(mismatch, err/max(sigma, 1.e-30))
    _need(information > 1.e-18, "rank")
    sigma = noise*np.linalg.norm(list(influence.values()))/information
    _need(np.isfinite(sigma+mismatch) and sigma > 0., "rank")
    return float(sigma), float(mismatch)


def _quantile(data, weights, p):
    order = np.argsort(data)
    c = np.cumsum(weights[order])
    return float(data[order[np.searchsorted(c, p*c[-1])]])


def _metrics(edges, bias):
    residuals, weights = [], []
    for edge in edges:
        error, _ = edge.profile(bias)
        n = edge.split
        # Predict the other end at each actual site in each direction.
        ab = abs((edge.db[:n]-bias)*np.expm1(error[:n]))
        ba = abs((edge.da[n:]-bias)*np.expm1(-error[n:]))
        residuals.extend((ab, ba))
        weights.extend(np.full(len(v), edge.mass*.5/len(v)) for v in (ab, ba))
    r, w = np.concatenate(residuals), np.concatenate(weights)
    return dict(median_px=_quantile(r, w, .5), p90_px=_quantile(r, w, .9),
                rms_px=float(np.sqrt((w*r)@r)))


def evaluate(links, bias_px):
    """Score a specified bias, profiling only the held links' free multipliers."""
    b = float(bias_px)
    _need(np.isfinite(b) and abs(b) <= 1., "bias_domain")
    with np.errstate(all="raise"):
        edges, pairs, visits = _prepare(tuple(links))
        return dict(pairs=pairs, visits=visits, links=len(edges), **_metrics(edges, b))


def audit(links, *, budget_px=.06109, noise_px=.25):
    """Return conditional fit diagnostics. Invalid or weak fits expose no offset."""
    links = tuple(links)
    row = dict(ok=False, reason="invalid", bias_px=None, sigma_px=None, links=len(links),
               pairs=0, visits=0, publishable=False)
    try:
        _need(np.isfinite([budget_px, noise_px]).all() and budget_px > 0. and noise_px > 0.,
              "bad_budget")
        with np.errstate(all="raise"):
            edges, pairs, visits = _prepare(links)
            row.update(pairs=pairs, visits=visits, zero=_metrics(edges, 0.))
            b = _minimum(edges)
            sigma, mismatch = _estimate(edges, b, noise_px)
            row.update(sigma_px=sigma, mismatch=mismatch)
            _need(mismatch <= 3., "inconsistent_transfer")
            _need(sigma <= budget_px, "insufficient_precision")
            _need(abs(b)+sigma < 1., "boundary")
            row.update(ok=True, reason="conditional", bias_px=float(b),
                       fit=_metrics(edges, b), resolved_from_zero=bool(abs(b) > 3.*sigma))
    except _Fail as exc:
        row["reason"] = str(exc)
    except (ArithmeticError, ValueError, TypeError, np.linalg.LinAlgError):
        row["reason"] = "invalid_numeric_input"
    return row
