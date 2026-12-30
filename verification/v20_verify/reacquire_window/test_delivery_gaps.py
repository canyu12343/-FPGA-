"""In-memory tests for window boundaries, conservation, timing and counters."""
from itertools import combinations_with_replacement
import unittest

import delivery_gaps as d
from geometry_v11.v20.reentry import draw_profile


class Delivery(unittest.TestCase):
    def test_sweep_against_every_integer_start(self):
        for points in combinations_with_replacement(range(8), 4):
            for width in (2, 4, 8):
                counts = [sum(i<=t<i+width for t in points) for i in range(9-width)]
                result = d.sweep(points, 8, width)
                self.assertEqual((result["count"], result["start_ns"], result["minimum_start_ticks"]),
                                 (min(counts), counts.index(min(counts)), counts.count(min(counts))))
        # A left departure and a simultaneous right arrival cancel.
        result = d.sweep(list(range(800)), 800, 400)
        self.assertEqual(result["count"], 400)
        self.assertEqual(result["below"][400]["start_ticks"], 0)
        self.assertEqual(result["below"][401]["start_ticks"], 401)
        with self.assertRaises(ValueError):
            d.sweep([2, 1], 8, 4)

    def test_different_stages_and_wrap(self):
        raw = list(range(1, 14))
        rx = [k for k in raw if k != 5]
        pc = [k for k in rx if k != 6]
        draw = [k for k in pc if k != 7]
        def shifted(rows):
            return [(k-7) & d.MASK for k in rows]
        row = d.ledger(*map(shifted, (rx, pc, draw,
                         [4,6,7,8,9,10,11], [3,4,7,8,9,10,11], [3,4,8,9])))
        self.assertEqual(row["no_rx"], shifted([5]))
        self.assertEqual(row["analysis"]["lost"], shifted([6]))
        self.assertEqual(row["analysis"]["into"], shifted([3]))
        self.assertEqual(row["presentation"]["lost"], shifted([7]))
        self.assertEqual(row["presentation"]["out"], shifted([10,11]))
        self.assertEqual((row["numbered"],row["net_crossing"],row["drawn"]), (8,-1,4))
        with self.assertRaisesRegex(ValueError, "window_slice"):
            d.ledger(rx,pc,draw,[3,6],pc,draw)

    def test_whole_session_edges_are_unknown(self):
        rows = [2,4,5,6,7]
        flow = d.ledger(rows, rows, [4,6], rows, rows, [4,6])
        self.assertEqual(flow["presentation"]["lost"], [5])
        self.assertEqual(flow["presentation"]["unobserved_edge"], [2,7])
        self.assertEqual(flow["no_rx"], [3])

    def test_skip_after_last_visible_id_is_not_a_delayed_draw(self):
        rx = [2,3,5,6,7,8,9,10,11]
        pc = [2,3,5,7,8,9,10,11]
        draw = [2,3,7,8,10,11]
        flow = d.ledger(rx,pc,draw,rx[1:-1],pc[:-1],draw[:3])
        inner = d.interior(draw[:3],[10.,20.,30.],set(rx),set(pc))
        self.assertEqual(inner["gaps"], dict(no_rx=1,no_analysis=1,no_draw=1))
        self.assertEqual(inner["bracketing_draws"], [3,7])
        self.assertEqual(flow["presentation"]["lost"], [5,9])
        self.assertEqual(flow["presentation"]["out"], [8,10])
        self.assertEqual(flow["analysis"]["into"], [2])
        self.assertEqual(flow["net_crossing"], -1)

    def test_clock_and_bounds(self):
        trace = {"begin":10., "end":35.}
        view = dict(before=[[0., 2., 10.1, 10.]]*4,
                    after=[[21000., 21002., 31.1, 10.]]*4, start=1000.,duration=20000.)
        host, eps = d.align(view, trace)
        self.assertAlmostEqual(host(10000.), 21.099)
        self.assertAlmostEqual(eps,.00135)
        group, edges = d.host_slice([(1.,1), (1.5,2), (2.,3), (3.,4)], 1., 3., eps)
        self.assertEqual(group, [1,2,3])
        self.assertEqual(edges, dict(count_bounds=[2,4],uncertain_edges=[1,4]))
        view["before"][0][-1] = 5.
        with self.assertRaisesRegex(ValueError, "clock_session"):
            d.align(view, trace)

    def test_counter_intervals_and_reset(self):
        rows = [(i,i+.05,i*100,i*5,v,0) for i,v in enumerate((0,2,5,6))]
        info = d.counters(rows, .3, 2.7, .01)
        self.assertEqual(info["driver_discards"], 3)
        self.assertEqual(info["possible_edge_discards"], 3)
        self.assertEqual(info["positive_intervals_ms"], [[700.,1750.,3]])
        rows[-1] = (3.,3.05,300,15,3,0)
        with self.assertRaisesRegex(ValueError, "reset"):
            d.counters(rows, .3, 2.7, .01)

    def test_observed_decisions_never_invented(self):
        stage = {1:.02, 2:.09, 3:.1005, 4:.13, 5:.14}
        rows = dict(analysed=[(t,i) for i,t in stage.items()], cuboid=[(.02,1),(.09,2)])
        client = dict(ids=[1,5], times=[100.,180.], client=[[0.]*5]*2)
        def detail():
            return d.detail(client, {1:(.01,),5:(.1,)}, stage, lambda ms:ms/1000.,
                            .001,0,2,[2,3,4],{1,2},draw_profile.verified(rows))
        self.assertIsNone(detail()["decision_unpainted"])
        tags = draw_profile.STATE
        codes = [tags["live"],tags["live"],tags["discovering"]|1,tags["lost"]|1,tags["checking"]|2]
        rows["decision_v20"] = dict(schema=1, states=list(draw_profile.STATES),
                                    reasons=list(draw_profile.REASONS), packed=bytes(codes).hex())
        info = detail()
        self.assertEqual(info["decision_unpainted"], {"live":1,"discovering":1,"lost/other":1})
        self.assertEqual(info["decision_drawn_without_model"], {"checking/settling":1})
        self.assertEqual(info["analysed_relative_to_previous_draw"], dict(before=1,after=1,uncertain=1))
        self.assertEqual(info["max_internal_pair"]["gap_ms"], 80.)
        rows["decision_v20"]["packed"] = "00"
        with self.assertRaises(ValueError):
            detail()

    def test_reject_unverified_input(self):
        for name in ("other", "../chain_20261230_034751_910998.json", "chain_20261230_034751_910998.json"):
            with self.assertRaisesRegex(ValueError, "unverified_name"):
                d.assess(name)


if __name__ == "__main__":
    unittest.main()
