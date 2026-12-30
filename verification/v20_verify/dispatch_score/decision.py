"""Independent rectangular passage check. Dimensions stay in their physical order."""

from itertools import permutations
from math import isclose, isfinite, prod

CASE = {
    'turnGuard': (False, 3), 'turnBare': (False, 0),
    'uprightGuard': (True, 3), 'uprightBare': (True, 0),
}
BINS = {'A': (300, 210, 160), 'B': (450, 340, 300), 'C': (600, 450, 400)}
LIMITS = (600, 450, 400)
PAD = 10   # mm in one axis: clearance is 5 mm on each side
EXPECTED = dict(divisor=6000, clearance=5, margin=3, upright=False, limits=list(LIMITS),
                bins=[dict(id=key, inner=list(v)) for key, v in BINS.items()])


def require(ok, why):
    if not ok:
        raise ValueError(why)


def check_dims(d):
    require(len(d) == 3 and all(type(x) in (float, int) and isfinite(x) and x > 0
                                for x in d), 'bad_dimension')


def poses(upright):
    return (order for order in permutations(range(3)) if not upright or order[2] == 2)


def clearance(dims, inner, order):
    return tuple(w - dims[axis] - PAD for w, axis in zip(inner, order, strict=True))


def truth(dims, upright, bins=BINS):
    """Minimum-volume gate by ruler only, without model, margin or predicted orientation."""
    check_dims(dims)
    if any(d > top for d, top in zip(sorted(dims, reverse=True), LIMITS)):
        return 'oversize'
    for key in sorted(bins, key=lambda b: prod(bins[b])):
        if any(min(clearance(dims, bins[key], p)) >= -1.e-9 for p in poses(upright)):
            return key
    return 'unfit'


def same(a, b):
    return len(a) == len(b) == 3 and all(isclose(x, y, rel_tol=1e-12, abs_tol=1e-9)
                                         for x, y in zip(a, b))


def inspect(dims, plan, key, bins=BINS):
    """Before joining labels, verify actual gate choice, tolerance and offered pose."""
    check_dims(dims)
    upright, percent = CASE[key]
    lo = truth([v * (1 - percent / 100.) for v in dims], upright, bins)
    hi = [v * (1 + percent / 100.) for v in dims]
    high = truth(hi, upright, bins)
    kind = plan['kind']
    require(kind == (high if lo == high else 'review'), 'different_rule')
    if kind not in bins:
        require(plan['oriented'] is plan['slack'] is None and plan['vertical'] == -1,
                'forced_route')
        return ()
    choices = [p for p in poses(upright) if p[2] == plan['vertical'] and
               same([hi[k] for k in p], plan['oriented']) and
               same(clearance(hi, bins[kind], p), plan['slack'])]
    best = max(min(clearance(hi, bins[kind], p)) for p in poses(upright))
    require(choices and isclose(min(plan['slack']), best, abs_tol=1.e-9), 'unknown_pose')
    return tuple(choices)


def assess(ruler, key, kind, orders, bins=BINS):
    optimal = truth(ruler, CASE[key][0], bins)
    if kind not in bins:
        return dict(kind=kind, sent=False, optimal=False, unsafe=False, larger=False)
    require(orders, 'missing_pose')
    # A horizontal tie must be safe in either indicated order. The upright
    # instruction is binding even if a different pose could have fitted.
    gap = min(min(clearance(ruler, bins[kind], order)) for order in orders)
    unsafe = optimal == 'oversize' or gap < -1.e-9
    return dict(kind=kind, sent=True, unsafe=unsafe, optimal=not unsafe and optimal == kind,
                larger=not unsafe and optimal != kind, gap_mm=gap)
