"""Single-thread, synthetic comparisons. No stream, disk dataset or held frames."""
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
from unittest import TestCase, main
from unittest.mock import patch
import os
import sys

for key in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS",
            "OPENCV_FOR_THREADS_NUM", "NUMEXPR_NUM_THREADS"):
    os.environ[key] = "1"
suite = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(suite / "differential"), str(suite / "print_fast")]
from test_gradient import observation, CAM, network, np, diff
from test_fast import paper, cv2
from geometry_v11.v20 import fast_freeze as fast, early_solver, still_fast, print_fast
from geometry_v11.v20.differential import stencil
from geometry_v11.v20.fast_freeze import association
from geometry_v11.v20.faceprint import ties

cv2.setNumThreads(1)


def fixture():
    return [observation(i) for i in range(3)]


def printed():
    v = fixture()
    layout = fast.layout_factory(v)
    p, _ = diff.fit(layout, v, CAM, layout.start, batched=True)
    train = paper(layout, p, 7894)
    check = paper(layout, p, 1029)
    return [replace(a, train=train[i], check=check[i]) for i, a in enumerate(v)]


def seal(visits, use_fast, log):
    args = dict(confirmed=True, same_support=True, batched=True, parallel=False, stats=log)
    if not use_fast:
        return early_solver.freeze(visits, **args)
    # Test-only substitution confined to the solver module for one serial call.
    # Both executions run the actual admission/identity/association/seal code.
    ground = SimpleNamespace(make=fast.layout_factory)
    with patch.object(early_solver, "print_fast", SimpleNamespace(Ground=ground)), \
            patch.object(early_solver, "differential", SimpleNamespace(fit=fast.fit)):
        return early_solver.freeze(visits, **args)


class Equality(TestCase):
    def same(self, a, b):
        a, b = np.asarray(a), np.asarray(b)
        self.assertEqual(a.shape, b.shape)
        self.assertEqual(a.dtype, b.dtype)
        if a.tobytes() != b.tobytes():
            np.testing.assert_array_equal(a, b)
            self.fail("numeric bytes differ")

    def compare(self, v, shift, linked, swap=False):
        layout = fast.layout_factory(v)
        if swap:
            layout.layout.along[1] = False
        p = layout.start + shift
        net = network(layout, p) if linked else None
        if net:
            # Unequal match counts. Never pad or change their weights.
            net = replace(net, pairs=[replace(t, p=t.p[:i+8], q=t.q[:i+8])
                                       for i, t in enumerate(net.pairs)])
        objective, _ = diff.functions(layout, v, CAM, net)
        old = stencil.Columns(layout, v, CAM, net, objective)
        new = fast.Columns(layout, v, CAM, net)
        self.same(old.residual(p), new.residual(p))
        self.same(old.jacobian(p), new.jacobian(p))
        q = p.copy()
        q[3] += .47
        self.same(old.jacobian(q), new.jacobian(q))
        self.same(old.jacobian(p), new.jacobian(p))

    def test_base_and_all_thirteen_columns(self):
        rng = np.random.default_rng(412)
        for i in range(4):
            v = fixture()
            if i == 1:
                v[2] = replace(v[2], constraints=())
            if i == 2:
                v = [replace(k, contour=None) for k in v]
            if i == 3:
                v[0] = replace(v[0], contour=None)
                v[2] = replace(v[2], constraints=())
            for linked in (False, True):
                with self.subTest(case=i, linked=linked):
                    shift = np.zeros(13) if not i else rng.uniform(-.006, .006, 13)
                    self.compare(v, shift, linked, swap=i == 1)

    def test_solver_and_diagnostics(self):
        v = [still_fast._Residuals(k) for k in fixture()]
        g = fast.layout_factory(v)
        for net in (None, network(g, g.start)):
            a, b = [], []
            x, left = diff.fit(g, v, CAM, g.start, net, batched=True, checkpoint=lambda: a.append(0))
            y, right = fast.fit(g, v, CAM, g.start, net, batched=True, checkpoint=lambda: b.append(0))
            self.assertEqual(len(a), len(b))
            self.same(x, y)
            for k in left:
                self.same(left[k], right[k])

    def test_full_ray_budget_and_unequal_lines(self):
        rng = np.random.default_rng(50383)
        v = fixture()
        for i, visit in enumerate(v):
            planes = []
            for j, plane in enumerate(visit.constraints):
                n = (768, 223, 199)[i] - 5 * j
                sample = rng.integers(0, len(plane.observed), n)
                rays = plane.rays[sample] + rng.normal(scale=1.e-4, size=(n, 3))
                planes.append(replace(plane, rays=rays, observed=plane.observed[sample],
                                      mass=rng.uniform(.02, .8, size=n)))
            e = visit.contour
            k = rng.integers(0, len(e.edges), 100 + 23 * i)
            # The native lines.extract result has a non-contiguous target.
            edge = replace(e, edges=e.edges[k], target=e.target[:, k], spread=e.spread[k])
            v[i] = replace(visit, constraints=tuple(planes), contour=edge)
        self.assertTrue(fast._ordinary(v, CAM, None))
        self.compare(v, rng.uniform(-.004, .004, 13), True)
        self.compare(v, rng.uniform(-.004, .004, 13), False)

    def test_refusals_and_fallback(self):
        v = fixture()
        g = fast.layout_factory(v)
        net = network(g, g.start)
        for solve in (diff.fit, fast.fit):
            invalid = g.start.copy()
            invalid[1] = invalid[0] + 5.
            with self.assertRaisesRegex(ValueError, "axis_inversion"):
                solve(g, v, CAM, invalid, batched=True)
            with self.assertRaisesRegex(ValueError, "unlinked_prints"):
                solve(g, v, CAM, g.start, replace(net, pairs=[]), batched=True)
        changed = replace(v[2], signatures=v[0].signatures)
        for apply in (False, True):
            with self.assertRaisesRegex(ValueError, "reused_exposure"):
                seal([v[0], v[1], changed], apply, {})
        with patch.object(diff, "fit", return_value=(None, None)) as original:
            fast.fit(g, v, CAM, g.start, batched=False)
            fast.fit(g, [object(), *v[1:]], CAM, g.start, batched=True)
            self.assertEqual(original.call_count, 2)

    def test_all_ncc_values_and_subpixel_ties(self):
        rng = np.random.default_rng(119302)
        for size in ((49, 55), (182, 221), (319, 441)):
            a, b = rng.integers(0, 256, (2, *size), dtype="u1")
            for count in (6, 39, 120):
                p = rng.uniform(-2, min(size) + 1, size=(count, 2)).astype("f")
                q = np.rint(p * 32) / 32 + 1./64
                for other in (b, a, np.full_like(a, 170)):
                    self.same(ties.correlation(a, other, p, q), association.correlation(a, other, p, q))

    def test_planes_matches_and_checkpoint_order(self):
        v = fixture()
        ref, new = print_fast.Ground.make(v), fast.layout_factory(v)
        for seed in (8044, 23498):
            train = paper(ref, ref.start, seed)
            for shift in (0., .002):
                p = ref.start.copy()
                p[6::3] += [shift, -shift, shift]
                c, d = [], []
                a = ref.print_net(p, CAM, train, checkpoint=lambda: c.append(0))
                b = new.print_net(p, CAM, train, checkpoint=lambda: d.append(0))
                self.assertEqual(c, d)
                self.assertEqual(a.trace(), b.trace())
                self.assertTrue(a.pairs)
                for x, y in zip(a.planes, b.planes, strict=True):
                    self.same(x.focal, y.focal)
                    self.assertEqual((x.axis, x.eye, x.side, x.view, x.slope),
                                     (y.axis, y.eye, y.side, y.view, y.slope))
                for x, y in zip(a.pairs, b.pairs, strict=True):
                    self.assertEqual((x.source, x.dest), (y.source, y.dest))
                    self.same(x.p, y.p)
                    self.same(x.q, y.q)
        count = []

        def stop():
            count.append(1)
            if len(count) == 6:
                raise RuntimeError("stop")

        with self.assertRaisesRegex(RuntimeError, "stop"):
            new.print_net(new.start, CAM, train, checkpoint=stop)
        self.assertEqual(len(count), 6)

    def test_stops_when_revoked(self):
        v = fixture()
        layout = fast.layout_factory(v)
        for n in (1, 2, 5):
            seen = []

            def check():
                seen.append(0)
                if len(seen) == n:
                    raise RuntimeError("cut")

            with self.assertRaisesRegex(RuntimeError, "cut"):
                fast.fit(layout, v, CAM, layout.start, batched=True, checkpoint=check)
            self.assertEqual(len(seen), n)

    def test_printed_plan_and_independent_blank(self):
        visits = printed()
        for blank in (False, True):
            if blank:
                visits = [replace(v, check=tuple(np.full_like(x, 129) for x in v.check))
                          for v in visits]
            control, log = {}, {}
            a, b = seal(visits, False, control), seal(visits, True, log)
            self.assertEqual(a.digest, b.digest)
            self.assertTrue(a.payload == b.payload)
            fit = b.unpack()["fits"]["linked"]
            self.assertEqual(fit["reason"], "ok")
            self.assertEqual(len(fit["associations"]), 2)
            self.assertEqual(fit["transfer"], "unlinked_prints" if blank else "ok")
            self.assertEqual(set(control), set(log))


if __name__ == "__main__":
    main()
