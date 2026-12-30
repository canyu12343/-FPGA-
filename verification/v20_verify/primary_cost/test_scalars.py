"""Only the scalar model and tiny Python callback probes. No solver imports."""
from itertools import product
import sys
import unittest

from costs import forecast, optimum, queue, report
from timers import observe


def case():
    return dict(rim=70, lid=50, primary=125, combine=115,
                accumulate=10, hypotheses=25, boundary=5, triples=3, outline=4, transitions=1,
                adjudicate=8, witness=3, witnesses=[dict(ns=3, reason=None)],
                fits=[dict(ns=20, adjust=15, reason=x) for x in (None, "a", "b", "a")])


class Costs(unittest.TestCase):
    def test_independent_optimum(self):
        for rows in [(), (7,), (11, 3, 29), (5, 11, 1, 19, 3)]:
            for g, rim, lid in [(0, 0, 0), (12, 14, 11), (3, 5, 99), (11, 17, 19)]:
                def join(order):
                    end = [g, rim, 0]
                    for lane, cost in zip(order, rows):
                        end[lane] = max(g, end[lane], lid if lane == 2 else 0)+cost
                    return max(end)
                best = min(map(join, product(range(3), repeat=len(rows))))
                self.assertEqual(best, optimum(g, rim, lid, rows))
                ready, order = queue(g, rim, lid, rows)
                self.assertEqual(join(order), ready)
                self.assertLessEqual(best, ready)

    def test_no_future_and_no_lid_barrier(self):
        a = queue(15, 20, 21, [7, 2, 90, 4])[1]
        self.assertEqual(a, [0, 1, 2, 0])
        self.assertEqual(queue(15, 20, 21, [7, 2, 1, 90])[1][:3], a[:3])
        self.assertEqual(queue(10, 12, 99, [1]), (12, [0]))
        self.assertEqual(forecast(dict(case(), lid=200))["modeled_base_ns"], 200)
        self.assertEqual(forecast(dict(case(), lid=200))["gain_ns"]["optimum"], 0)

    def test_nonadditive_sensitivity(self):
        out = forecast(case())
        self.assertEqual(out["modeled_base_ns"], 125)
        self.assertEqual(out["after_join_ns"], 10)
        gains = out["gain_ns"]
        self.assertEqual(gains["fits_2x"], 40)
        self.assertEqual(gains["generation_ceiling"], 35)
        self.assertEqual(gains["both_ceiling"], 45)
        self.assertLess(gains["fifo_1ms"], 0)
        self.assertLessEqual(gains["fifo"], gains["optimum"])

    def test_early_exit_and_summary(self):
        t = dict(case(), primary=35, combine=None, fits=[], adjudicate=0, witness=0, witnesses=[])
        out = forecast(t)
        self.assertEqual(out["modeled_base_ns"], 70)
        self.assertIsNone(out["after_join_ns"])
        self.assertEqual(set(out["gain_ns"].values()), {0})
        item = dict(time=dict(ns=t, rim_reason=None, sides_reason="stop", lid_reason=None),
                    peak={}, projection=out, final_reason="stop")
        stats = report([item, dict(item, projection=None)])
        self.assertEqual(stats["no_join"], 1)
        self.assertEqual(stats["not_entered"], {"stop":1})
        self.assertIsNone(stats["measured_ms"]["combine"])

    def test_impossible_times(self):
        t = case()
        for wrong in (dict(combine=None), dict(fits=t["fits"]*3), dict(triples=45),
                      dict(primary=1), dict(rim=-1), dict(combine=101)):
            with self.assertRaises(ValueError):
                forecast(dict(t, **wrong))

    def test_nested_rejection_and_teardown(self):
        def inner(refuse):
            if refuse:
                raise ValueError("no_support")
            return 12
        def outer():
            for flag in (True, False):
                try:
                    return inner(flag)
                except ValueError:
                    continue
        before = [sys.monitoring.get_tool(i) for i in (3, 4)]
        with observe(evaluate=outer, adjust=inner) as calls:
            self.assertEqual(outer(), 12)
        self.assertEqual([(k,p,r) for k,p,_,r,_ in calls],
                         [("adjust","evaluate","no_support"), ("adjust","evaluate",None),
                          ("evaluate",None,None)])
        self.assertGreaterEqual(calls[2][2], calls[0][2]+calls[1][2])
        with self.assertRaises(ValueError):
            with observe(evaluate=inner):
                inner(True)
        self.assertEqual(before, [sys.monitoring.get_tool(i) for i in (3, 4)])


if __name__ == "__main__":
    unittest.main()
