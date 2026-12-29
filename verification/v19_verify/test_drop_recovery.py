"""Small independent reference for time-to-return, loss attribution and wrap."""
import unittest

from drop_recovery import after_breaks, occupancy, skipped, transport, MASK


def rows(keys, offset=0):
    return [(k*.025,(k+offset)&MASK) for k in keys]


class Recovery(unittest.TestCase):
    def test_wrap_and_layers(self):
        start=MASK-2
        got=skipped(rows([0,1,3,4,5,6,7,8],start),rows([1,3,5,6,7,8],start),
                    rows([1,5,8],start))
        # ID 2 did not arrive, 4 was not analysed, 3/6/7 were not displayed.
        self.assertEqual((got["rx_missing"],got["analysis_skip"],got["render_skip"]),(1,1,3))
        self.assertEqual(got["worst"][0]["ms"],100.)

    def test_no_loss_and_stall(self):
        base=rows(range(5))
        display=[(i*.15,i) for i in range(4)]
        summary=skipped(base,base,display)
        self.assertEqual(summary["gaps_above_50ms"],3)
        self.assertEqual(summary["render_skip"],0)

    def test_censored(self):
        obs=after_breaks(rows([0,1,3,4,6,8,9,11]),{1,4,8,9},0.,1.)
        self.assertEqual((obs["events"], obs["censored"], obs["by_100ms"]),(3,2,1))
        self.assertEqual(obs["recovered_p50_p95_max_ms"],[25.]*3)
        obs=after_breaks(rows([1,4,5]),set(),0.,1.)
        self.assertEqual(obs["events"],0)
        self.assertIsNone(obs["recovered_p50_p95_max_ms"])

    def test_do_not_invent_time(self):
        base=rows([1,2,3])
        for values in (rows([1,1]),rows([1,0]),rows([1,4]),[(1.,1),(0.,2)]):
            with self.assertRaises((ValueError,RuntimeError,AssertionError)):
                skipped(base,base,values)
        self.assertIsNone(transport({}))

    def test_cuboid_ledger_includes_each_id_once(self):
        draw = [(0., MASK-1), (.2, 2), (.7, 3), (1., 4)]
        view = dict(models=[MASK-1, 2, 4],
                    spatial=[[MASK-1, "cuboid"], [3, "facets"], [4, "cuboid"]])
        miss = dict(rx_missing=1, analysis_skip=1, render_skip=1)
        r = occupancy(draw, view, 2., miss)
        self.assertEqual(r["layers"], dict(miss, no_cuboid=1, withheld_3d=1, drawn_3d=2))
        self.assertEqual(r["exposures"], 7)
        self.assertEqual(r["lowest_counts"], {"1": 1, "5": None, "10": None})
        self.assertEqual(r["internal_max_ms"], 1000.)
        self.assertIsNone(occupancy(draw, {"models": []}, 2., miss))

    def test_no_visible_box_or_wrong_overlay(self):
        draw = rows(range(100))
        miss = dict(rx_missing=0, analysis_skip=0, render_skip=0)
        r = occupancy(draw, dict(models=[1], spatial=[]), 10., miss)
        self.assertEqual(r["layers"]["withheld_3d"], 1)
        self.assertEqual(r["lowest_counts"]["10"], 0)
        self.assertEqual(r["gap_max_ms"], 10000.)
        self.assertIsNone(r["internal_max_ms"])
        for ids in ([1, 1], [2, 1], [3]):
            with self.assertRaises((ValueError,RuntimeError,AssertionError)):
                occupancy(draw, dict(models=[1, 2], spatial=[[k, "cuboid"] for k in ids]), 10., miss)

    def test_boundary(self):
        r=rows([0,2,3,4,6,7])
        event=after_breaks(r,{0,3,4,7},.05,.175)
        self.assertEqual((event["events"],event["censored"]),(1,1))


if __name__=="__main__":
    unittest.main()
