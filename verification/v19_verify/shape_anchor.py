"""Upper bounds for fixing only one extent or preserving contact with the floor.

Post-seal only. No calibration file, image, model proposal, fit or threshold
table. The aggregate counts permit even invisible corners and impossible
reprojections, hence they bound the corresponding physical families above.
"""
import argparse
from collections import Counter
from hashlib import sha256
from itertools import product
from pathlib import Path

import dev_roll as d
from shape_bound import previous

np = d.np


def orthogonal(item):
    """Recover the midpoint lever arm from the already projected corner pairs."""
    pts = np.array(item["corners"])
    x, _, z = pts.T
    left, right = [np.asarray(item[k])[:, 0] for k in ("left", "right")]
    fx, cx = np.polyfit(x/z, left, 1)
    product_fb, gap = np.polyfit(1./z, left-right, 1)
    d.require(fx > 0. and product_fb > 0. and np.max(abs(left-fx*x/z-cx)) < 1.e-6 and
              np.max(abs(left-right-product_fb/z-gap)) < 1.e-6, "unknown optical frame")
    center = pts.mean(0)-[.5*product_fb/fx, 0., 0.]
    legs = pts[[2, 4, 1]]-pts[0]
    legs[:2] = legs[np.argsort(-np.linalg.norm(legs[:2], axis=1))]
    spans = np.linalg.norm(legs, axis=1)
    axes = legs/spans[:, None]
    d.require(np.allclose(spans, item["dims"], atol=1.e-6, rtol=1.e-8) and
              np.max(abs(axes@axes.T-np.eye(3))) < 1.e-7 and
              abs(np.linalg.norm(center)-item["rig_range_mm"]) < 1.e-6,
              "inconsistent orthogonal frame")
    return spans, axes@center


def corridor(center, changes, limits):
    """Exact range intersection when signed center shifts vary independently."""
    left, right = sorted(limits)
    a, b = center+np.sort(changes, axis=0)
    minimum = np.linalg.norm(np.maximum(a, 0.)+np.minimum(b, 0.))
    maximum = np.linalg.norm(np.maximum(abs(a), abs(b)))
    return bool(maximum > left and minimum < right)


def ceiling(item, truth, percent):
    side, center = orthogonal(item)
    scales = np.array([1.-.01*percent, 1.+.01*percent])
    names = ("long_only", "short_only", "height_only")
    possible = dict.fromkeys(names, False)
    fixed = False
    radial = scales*truth[4]
    for order in ([0, 1, 2], [1, 0, 2]):
        # Either length order is legal. The published dimensions are sorted.
        lo, hi = bounds = scales[:, None]*np.array(truth)[order]
        for i, name in enumerate(names):
            others = np.arange(3) != i
            if not ((lo[others] < side[others]) & (side[others] < hi[others])).all():
                continue
            vmin, vmax = side[i]*scales*truth[3]/item["volume_cm3"]
            allowed = np.array([max(lo[i], vmin), min(hi[i], vmax)])
            if allowed[0] >= allowed[1]:
                continue
            # H goes up from the measured foot. Horizontal spans may keep
            # either surface fixed, or extend symmetrically around the center.
            for direction in ((1.,) if i == 2 else (-1., 0., 1.)):
                change = np.zeros((2, 3))
                change[:, i] = direction*.5*(allowed-side[i])
                possible[name] |= corridor(center, change, radial)
        # Looser multi-axis upper bound. Fix a base vertex, a base-edge
        # midpoint or the footprint center. Ignore the volume requirement.
        for sx, sy in product((-1., 0., 1.), repeat=2):
            change = .5*(bounds-side)*np.array([sx, sy, 1.])
            fixed |= corridor(center, change, radial)
    any_one = any(possible.values())
    d.require(not any_one or fixed, "one-axis bound exceeds relaxed three-axis bound")
    return dict(**possible, any_single_extent=any_one, fixed_anchor_upper=fixed)


def main(predict, score):
    p, s = previous(predict, score)
    methods = {}
    for m in p["methods"]:
        counts = Counter()
        for row in s["rows"]:
            if row["role"] != "measured":
                continue
            counts["n"] += 1
            measured = row[m]
            if "estimate" not in measured:
                continue
            item = p["rows"][row["source"]][m]
            upper = ceiling(item, measured["truth"], measured["limit_pct"])
            d.require(not measured["pass_all"] or all(upper.values()), "excluded a passing control")
            counts.update(dict(observed=1, all5=int(measured["pass_all"]), **upper))
        methods[m] = dict(counts)
        print(m, dict(counts))
    d.save("shape_anchor", dict(type="post_seal_anchor_ceiling", prediction=s["source"],
           score=sha256(d.path(score).read_bytes()).hexdigest(),
           grader=sha256(Path(__file__).read_bytes()).hexdigest(), summary=methods,
           development_only=True, blind=False, board=False, deployable=False))


if __name__ == "__main__":
    cli = argparse.ArgumentParser()
    cli.add_argument("predict")
    cli.add_argument("score")
    main(**vars(cli.parse_args()))
