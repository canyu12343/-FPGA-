"""Scalar schedule checks only. No production imports or replay."""
import unittest

from schedule import project, simulate


def trace(pairs, *, lid=40, prep=5, tail=3, main=48, combine=32):
    rows = [dict(index=i, next_ns=g, evaluate_ns=f, reason=None) for i, (g, f) in enumerate(pairs)]
    total = prep + tail + sum(g+f for g, f in pairs)
    return dict(lid_ns=lid, primary_ns=main, combine_ns=combine,
                rim=dict(prepare_ns=prep, rows=rows, tail_ns=tail, total_ns=total))


class Schedule(unittest.TestCase):
    def test_overlap_single_ready(self):
        d = trace([(5,25), (4,20), (9,10)])
        fit = simulate(d["rim"], 40, "prefetch")
        self.assertEqual(fit["issued"], [(0,"fit",10,10,35), (1,"fit",14,35,55),
                                         (2,"fit",44,55,65)])
        r = project(d)
        self.assertEqual(r["serial"]["span_ns"], 97)
        self.assertEqual(r["prefetch"]["gain_ns"], 16)

    def test_lid_cannot_take_an_earlier_row(self):
        d = trace([(5,25), (4,20), (9,10)])
        self.assertEqual(simulate(d["rim"], 40, "lend")["issued"],
                         [(0,"rim",10,10,35), (1,"rim",39,39,59), (2,"lid",68,68,78)])
        self.assertEqual(simulate(d["rim"], 40, "both")["issued"][-1], (2,"lid",44,44,54))
        # Changing a future cost or refusal cannot affect earlier dispatch.
        d["rim"]["rows"][2].update(reason="broken_outline", evaluate_ns=200)
        self.assertEqual(simulate(d["rim"], 40, "both")["issued"][-1][:4], (2,"lid",44,44))

    def test_final_next_is_real_work(self):
        d = trace([(5,60)], tail=30, lid=10)
        out = project(d)
        self.assertEqual(out["prefetch"]["rim_ns"], 70)
        self.assertEqual(out["lend"]["gain_ns"], 30)
        self.assertEqual(project(trace([(5,60)], tail=0))["prefetch"]["gain_ns"], 0)

    def test_wait_only_at_join(self):
        d = trace([(5,60)], tail=30, lid=90, main=80, combine=50)
        out = project(d)
        self.assertEqual(out["serial"]["span_ns"], 130)
        self.assertEqual(out["prefetch"]["span_ns"], 100)
        d["combine_ns"] = None
        self.assertEqual(project(d)["prefetch"]["gain_ns"], 10)
        d["lid_ns"] = 300
        self.assertEqual(project(d)["both"]["gain_ns"], 0)

    def test_no_rows_or_no_slack(self):
        for d in (trace([]), trace([(3,4),(1,1)], main=100, combine=90)):
            self.assertTrue(all(r["gain_ns"] == 0 for r in project(d).values()))

    def test_both_workers_drain_and_keep_issuance_order(self):
        d = trace([(0,100),(2,1),(2,1)], lid=6, tail=0)
        run = simulate(d["rim"], 6, "both")
        self.assertEqual([r[1] for r in run["issued"]], ["fit","lid","lid"])
        self.assertEqual(run["rim_ns"], 105)

    def test_relaxation_does_not_drive_dispatch(self):
        d = trace([(3,31),(3,64),(6,12)], lid=25, main=4, combine=1)
        out = project(d)
        self.assertEqual(out["lend"]["loans"], 1)
        self.assertGreater(out["lend"]["gain_ceiling_ns"], out["lend"]["gain_ns"])
        for r in out.values():
            self.assertGreaterEqual(r["gain_ceiling_ns"], r["gain_ns"])

    def test_invalid(self):
        for change in (dict(index=1), dict(evaluate_ns=-1), dict(next_ns=1.5)):
            d = trace([(3,4)])
            d["rim"]["rows"][0].update(change)
            with self.assertRaises(ValueError):
                project(d)
        with self.assertRaises(ValueError):
            project(trace([(1,2)]*13))
        d = trace([(3,4)])
        d["rim"]["total_ns"] += 1
        with self.assertRaises(ValueError):
            project(d)


if __name__ == "__main__":
    unittest.main()
