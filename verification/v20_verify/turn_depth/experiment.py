"""Fixed paired, bounded numerical experiment. Run via check.py --experiment."""
from dataclasses import dataclass
import math

import numpy as np

from solver import solve
from trajectory import RIGS, STOPS, MATCHED, draw_noise, encode, forward, scene


ALL = np.ones_like(STOPS)
ARMS = (("A", STOPS, False), ("B", ALL, False), ("C", ALL, True),
        ("B24", MATCHED, False), ("C24", MATCHED, True))
BIAS = (-.20, 0., .20)


@dataclass(frozen=True)
class Outcome:
    scale_pct: float
    volume_pct: float
    offset_error: float
    sides_pass: bool
    five_pass: bool


def score(fit, geom, rig, bias, limit):
    """Only this evaluator sees both the candidate and physical truth."""
    if fit is None:
        return Outcome(math.inf, math.inf, math.inf, False, False)
    ratio = (rig.focal*rig.baseline/fit.slope)/geom.sides[2]
    e = abs(ratio-1.)*100.
    v = abs(ratio**3-1.)*100.
    return Outcome(e, v, abs(fit.offset_px-bias), e < limit, max(e, v) < limit)


def predict(x, raw):
    result = {}
    for arm, use, free in ARMS:
        try:
            result[arm] = solve(x[use], raw[use], offset=free)
        except ValueError as exc:
            if str(exc) not in ("empty_exposure", "offset_not_observable", "nonphysical_scale"):
                raise
            result[arm] = None
    return result


def sweep(room):
    rows = []
    for index in range(6):
        geom = scene(index)
        limit = (1.5, 2., 3.)[index//2]
        for ri, rig in enumerate(RIGS):
            room()
            u, v, d, paths = forward(geom, rig)
            noise = draw_noise(rig, u, v, 49000+2*index+ri)
            for bias in BIAS:
                q = encode(d, noise, bias)
                for drift, inv in paths.items():
                    fitted = predict(inv, q)
                    result = {k: score(f, geom, rig, bias, limit) for k, f in fitted.items()}
                    rows.append((rig.height, bias, drift, result))
    if len(rows) != 72:
        raise ValueError("incomplete_design")
    return rows


def quantile(values, p):
    """Linear empirical quantile; refusals retain infinite loss."""
    a = sorted(values)
    t = p*(len(a)-1)
    lo, hi = math.floor(t), math.ceil(t)
    if lo == hi or not math.isfinite(a[hi]):
        return a[hi]
    return a[lo]+(t-lo)*(a[hi]-a[lo])


def summary(pairs, arm, reference):
    pred = [r[arm] for r in pairs]
    base = [r[reference] for r in pairs]
    series = lambda attr: [getattr(x, attr) for x in pred]
    return dict(n=len(pred), refused=sum(not math.isfinite(x.scale_pct) for x in pred),
                side50=quantile(series("scale_pct"), .5),
                side90=quantile(series("scale_pct"), .9),
                volume50=quantile(series("volume_pct"), .5),
                volume90=quantile(series("volume_pct"), .9),
                offset50=quantile(series("offset_error"), .5),
                sides=sum(series("sides_pass")), five=sum(series("five_pass")),
                gain=sum(a.five_pass and not b.five_pass for a, b in zip(pred, base)),
                loss=sum(b.five_pass and not a.five_pass for a, b in zip(pred, base)),
                worse=sum(a.volume_pct > b.volume_pct for a, b in zip(pred, base)))


def report(rows):
    def subset(height=None, bias=None, drift=0.):
        return [q for h, b, g, q in rows if g == drift and (height is None or height == h)
                and (bias is None or bias == b)]

    print("Ideal trajectory: per rig and bias, n=6 per cell")
    print("height bias   arm  side50/90%    volume50/90%  |b_err|50px  S five  gain/loss vs A")
    for h in (480, 720):
        for b in BIAS:
            batch = subset(h, b)
            for arm in ("A", "B", "C"):
                s = summary(batch, arm, "A")
                print(f"{h:4d} {b:+.2f} {arm:>4}  {s['side50']:5.2f}/{s['side90']:5.2f}   "
                      f"{s['volume50']:5.2f}/{s['volume90']:5.2f}     {s['offset50']:.3f}    "
                      f"{s['sides']:2d}  {s['five']:2d}     +{s['gain']}/-{s['loss']}")
    print("Both rigs pooled for paired controls. Reused observations are not independent.")
    print("drift  bias   arm/ref n ref'd side50/90%   volume50/90%  |b_err|50px S five gain loss worseV")
    for drift in (0., .5):
        for b in (None, *BIAS):
            batch = subset(bias=b, drift=drift)
            for arm, ref in (("A","A"), ("B","A"), ("C","A"), ("C","B"), ("B24","A"), ("C24","B24")):
                s = summary(batch, arm, ref)
                tag = "all" if b is None else f"{b:+.2f}"
                print(f"{drift:.1f} {tag:>6} {arm+'/'+ref:>7} {s['n']:2d}  {s['refused']:2d}  "
                      f"{s['side50']:5.2f}/{s['side90']:5.2f}   "
                      f"{s['volume50']:5.2f}/{s['volume90']:5.2f}     {s['offset50']:.3f}   "
                      f"{s['sides']:2d}  {s['five']:2d}  +{s['gain']:2d}  -{s['loss']:2d}  {s['worse']:2d}")
