"""Numerical edge cases derived in memory from the same E97 development roll."""
from collections import Counter
from unittest.mock import patch

if __name__ == "__main__":
    import metric_runtime
    metric_runtime.single_worker()

# Import the V19 comparator before dev_roll exposes the V11 reader directory.
from cold_compare import compare
import dev_roll as d
from dev_roll import np, require
from geometry_v11 import burst, field_edges, measure
from geometry_v11.optics import support, native
from geometry_v11.v19 import cold_kernel as k, cold_seed, cold_lid, cold_sides


def outcome(fn, *args):
    try:
        return fn(*args)
    except measure.NUMERIC as exc:
        return "rejected", str(exc)


def reference_delta(chart, eyes, x, y, a, offset):
    out = []
    for eye, image in enumerate(eyes):
        lower, below = chart.sample(image, x, y+offset, a, eye)
        upper, above = chart.sample(image, x, y-offset, a, eye)
        out.append((lower-upper)*(below & above))
    return np.asarray(out)


def reference_columns(chart, eyes, x, y, a, level):
    components = []
    for eye, image in enumerate(eyes):
        values, valid = chart.sample(image, x[None], y, a, eye)
        diff = values[:, 4:]-values[:, :-4]
        if np.size(a) == 1:
            change = values[:, 8:]-values[:, :-8]
            polarity = np.sign(np.median(change, 0))
            ratio = np.mean((change*polarity > level) & valid[:, 4:-4], 0)
            energy = np.maximum(0., diff[:, 2:-2]*polarity)
        else:
            polarity = np.sign(np.median(diff, 0))
            energy = np.clip(diff*polarity/level, 0., 1.)*(valid[:, 4:] & valid[:, :-4])
            ratio = energy.mean(0)
        components.append([polarity, ratio, np.median(energy, 0)])
    return np.asarray(components).transpose(1, 0, 2)


def reference_strips(x, a, index, minimum):
    out = []
    for key in np.unique(index):
        hit = index == key
        if hit.sum() >= minimum:
            out.append([np.median(x[hit]), np.median(a[hit])])
    return np.asarray(out, dtype=float).reshape(-1, 2)


def reference_stack(key, rise):
    h, w = 720, 384
    acc = np.bincount(key, minlength=h*w).astype("f").reshape(h, w)
    lo, hi = np.full(w*h, np.inf, "f"), np.zeros(w*h, "f")
    np.minimum.at(lo, key, rise)
    np.maximum.at(hi, key, rise)
    return acc, lo, hi


def receipt_guards():
    # Verify malformed metadata without changing either the local DLL or its receipt.
    dll, _ = k.paths()
    digest = k.digest
    with patch.object(k, "digest", lambda p: "bad" if p == dll else digest(p)):
        try:
            k.library.__wrapped__()
        except RuntimeError as exc:
            require(str(exc) == "cold_kernel_digest", "wrong receipt rejection")
        else:
            raise AssertionError("invalid kernel digest loaded")


def checks(chart, ev, count):
    eyes = ev.eyes
    view = cold_seed.prepare(chart, eyes)
    require(isinstance(view, cold_seed.Nomination), "inactive native chart")
    require(cold_seed.probes(view) == (cold_lid, cold_sides), "wrong candidate probes")
    require(cold_seed.probes(chart) == (None, None), "default probe routes changed")
    require(cold_seed.prepare(chart, (eyes[0][:, ::-1], eyes[1])) is chart,
            "noncontiguous inputs did not delegate")
    with patch.object(k, "library", lambda: None):
        require(cold_seed.prepare(chart, eyes) is chart, "missing optional build")
    count["delegation"] += 2
    with patch.object(k, "library", side_effect=RuntimeError("cold_kernel_digest")):
        require(outcome(cold_seed.prepare, chart, eyes) == ("rejected", "cold_kernel_invalid"),
                "bad installation did not block nomination")
    count["damaged_build"] += 1

    q, valid = ev.observed
    v, u = np.nonzero(valid)
    require(u.size >= 512, "insufficient development probes")
    ids = np.linspace(0, len(v)-1, 512, dtype=int)
    pixels = np.column_stack([u[ids], v[ids]])
    code = q[v[ids], u[ids]]/64.
    x, y, a = chart.chart(pixels, code)
    oversized = np.broadcast_to(x[0], (32767,))
    require(outcome(k.columns, chart, eyes, oversized, y[:61, None], a[0], 2.)
            == ("rejected", "invalid_probe"), "oversized probe accepted")
    count["probe_length"] += 1
    for points, codes in ((pixels, code), (pixels.copy(), code.copy()),
                          (pixels, code), (pixels[::-1], code[::-1]),
                          (pixels, code), (pixels, code[::-1])):
        compare(chart.chart(points, codes), view.chart(points, codes), "chart")
        count["chart"] += 1

    # Sparse bins, ties, even and odd populations, and gaps with no eligible bin.
    for take in (slice(None), slice(None, None, -1), slice(0, 0), slice(None, None, 7)):
        xx, aa = x[take], a[take]
        idx = np.floor(xx/5.).astype(int)
        for minimum in (1, 5, 6, 7):
            compare(reference_strips(xx, aa, idx, minimum), k.strips(xx, aa, idx, minimum),
                    "strip median")
            count["strips"] += 1
    # Explicit small populations on either side of the six-return cutoff.
    bins = np.repeat(np.array([-4096, -2, 0, 4095], int), [5, 6, 7, 8])
    compare(reference_strips(x[:26], a[:26], bins, 6), k.strips(x[:26], a[:26], bins, 6),
            "strip cutoff")
    count["strip_cutoff"] += 1
    for extreme in (-4097, 4096):
        require(k.strips(x, a, np.full(x.size, extreme, int), 6) is None, "wide bin")
        count["strip_fallback"] += 1

    # Many occupants per cell, including equal Q6 returns and reversed input order.
    keys = v//8*384+u//8
    rise = q[v, u]/64.
    for take in (slice(None), slice(None, None, -1)):
        compare(reference_stack(keys[take], rise[take]), k.stack(keys[take], rise[take], 720, 384),
                "upright extrema")
        count["stack"] += 1

    # Probe the entire chart, including the field-of-view cutoffs. This never
    # alters the pixels. Compare valid masks and both intensity polarities.
    grid = y.reshape(16, 32)
    for offset in (1.45, 1.5, 1.6):
        for xx, aa in ((x[:32], a[:32]), (x.reshape(grid.shape), a.reshape(grid.shape))):
            args = chart, eyes, xx, grid, aa, offset
            compare(outcome(reference_delta, *args), outcome(k.delta, *args), "binocular delta")
            count["delta"] += 1
    if abs(chart.scan[0][5]) > 1.e-6:
        m = chart.scan[0]
        behind = ((x[:32]*m[2]+m[8]+10.)/m[5])[None]
        args = chart, eyes, x[:32], behind, a[:32], 1.45
        rejected = outcome(k.delta, *args)
        compare(outcome(reference_delta, *args), rejected, "behind camera")
        require(rejected == ("rejected", "chart_behind_camera"), "behind camera accepted")
        count["behind"] += 1

    for length in (9, 16, 21, 55, 104, 149, 400):
        grid = np.sort(x[:length])
        for points, codes, level in ((y[:61, None], a[length], 2.),
                                     (y[:51, None]*a[:length]/a[length], a[:length], 20.)):
            args = chart, eyes, grid, points, codes, level
            compare(outcome(reference_columns, *args), outcome(k.columns, *args), "columns")
            count["columns"] += 1
    for length in (1, 2, 3, 4, 5, 7, 8, 9, 16, 21, 33, 57, 61, 78, 105, 177):
        take = slice(length-1, None, -1)
        for eye, im in enumerate(eyes):
            args = im, eye, x[take], y[take], a[take]
            compare(outcome(field_edges.offsets, chart, *args),
                    outcome(cold_lid.offsets, view, *args), "edge offsets")
            count["offsets"] += 1


def main():
    require(native.connect() and k.library() is not None, "build local kernels first")
    receipt_guards()
    count = Counter()
    for _, frames, cam in d.samples():
        ev = native.Evidence(frames)
        motion = burst.check([(f["raw_left"].copy(), f["raw_right"].copy()) for f in frames])
        chart, _ = support.fit(ev, cam, motion)
        checks(chart, ev, count)
        count["groups"] += 1
    require(count["groups"] == count["behind"] == 27, "incomplete edge coverage")
    print("Matched edge cases", dict(count), "peak MiB", metric_runtime.peak_mib())


if __name__ == "__main__":
    main()
