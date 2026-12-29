"""Keep the original support set, including negative evidence elsewhere."""
from types import SimpleNamespace as Obj
from unittest import TestCase, main
from unittest.mock import patch
from test_repeatable import r, np


class Isolate(TestCase):
    def setUp(self):
        y, x = np.indices((17, 40)).reshape(2, -1)
        x += 30
        y += 30
        faces = [np.arange(600), np.arange(600, 680)]
        bands = [[chunk for coord in (x, y) for chunk in np.array_split(
            face[np.argsort(coord[face], kind="stable")], 4)] for face in faces]
        self.p = Obj(x=x, y=y, by_face=faces, regions=bands, supported=[1, 2])
        self.original = Obj(patch=self.p)
        self.q = np.full((480, 640), 600, "u2")
        self.obs = np.ones_like(self.q, dtype=bool)
        self.voted = self.obs.copy()
        self.voted[:10] = False
        self.voted[y[0], x[0]] = False
        self.voted[y[-1], x[-1]] = False
        self.selected = self.voted.copy()
        self.selected[y[600::3], x[600::3]] = False
        self.start = Obj(chart=None, engine=self.original,
                         evidence=Obj(observed=(self.q, self.obs), eyes=()),
                         proposal=dict(method="facets"), trace=dict(local_certified=True))
        self.promoted = Obj(patch=Obj(supported=[0, 1, 2]))
        self.calls = []

    def refit(self, chart, eyes, q, keep, box):
        self.assertIs(q, self.q)
        self.calls.append(keep.copy())
        if len(self.calls) < 3:
            return self.promoted
        p = self.p
        ok = keep[p.y, p.x]
        ids = [np.arange(600), np.arange(600, int(ok.sum()))]
        return Obj(patch=Obj(x=p.x[ok], y=p.y[ok], by_face=ids, supported=[1, 2]))

    def run_plan(self, make):
        with (patch.object(r, "shared", return_value=self.voted),
              patch.object(r, "patterned", return_value=self.selected),
              patch.object(r.current, "Refit", side_effect=make)):
            return r.prospective(self.start)

    def test_only_prior_wall_inliers_can_be_pruned(self):
        before = [a.tobytes() for a in (self.q, self.obs, self.voted, self.selected)]
        engine = self.run_plan(self.refit)
        self.assertEqual(len(self.calls), 3)
        self.assertIsNot(engine, self.original)
        self.assertTrue(self.start.trace["isolated_probes"])
        self.assertTrue(self.start.trace["texture_probes"])
        self.assertTrue(self.calls[2][:10].all())
        p = self.p
        expected = self.obs.copy()
        y, x = p.y[600:], p.x[600:]
        expected[y, x] = self.selected[y, x]
        np.testing.assert_array_equal(self.calls[2], expected)
        self.assertEqual(len(engine.patch.by_face[0]), 600)
        self.assertEqual(before, [a.tobytes() for a in (self.q, self.obs, self.voted, self.selected)])

    def test_same_counts_but_shifted_addresses_rejected(self):
        for pos in (0, -1):
            self.calls.clear()

            def make(*args):
                cand = self.refit(*args)
                if len(self.calls) == 3:
                    cand.patch.x[pos] += 1
                return cand

            self.assertIs(self.run_plan(make), self.original)
            self.assertNotIn("isolated_probes", self.start.trace)

    def test_never_promote_an_unwitnessed_roof(self):
        self.assertIs(self.run_plan([self.promoted]*3), self.original)
        self.assertIs(self.run_plan([self.promoted, self.promoted, ValueError()]), self.original)
        self.assertNotIn("isolated_probes", self.start.trace)

    def test_no_special_case_for_failed_or_disappearing_wall(self):
        missing = Obj(patch=Obj(supported=[1]))
        for failed in (ValueError(), missing):
            self.assertIs(self.run_plan([failed, self.promoted]), self.original)
        self.start.proposal["method"] = "walls"
        self.assertIs(self.run_plan([self.promoted]*2), self.original)

    def test_no_new_address_even_on_the_existing_wall(self):
        self.selected[self.p.y[-1], self.p.x[-1]] = True
        self.assertIs(self.run_plan([self.promoted]*2), self.original)

    def test_unmodified_preferred_plans_win(self):
        preferred = Obj(patch=Obj(supported=[1, 2]))
        self.assertIs(self.run_plan([preferred]), preferred)
        self.assertTrue(self.start.trace["texture_probes"])
        self.assertIs(self.run_plan([self.promoted, preferred]), preferred)
        self.assertFalse(self.start.trace["texture_probes"])
        self.assertNotIn("isolated_probes", self.start.trace)


if __name__ == "__main__":
    main()
