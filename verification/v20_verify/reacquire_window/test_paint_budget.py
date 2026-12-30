"""Pure scalar path. Never opens a device, a station trace or a browser."""
from copy import deepcopy
import unittest
import paint_budget as b
from geometry_v11.v20.reentry import draw_profile as p


class Paint(unittest.TestCase):
    def test_wrap_and_missing(self):
        rx = [b.MASK-1, b.MASK, 2, 3, 4, 5, 6, 7, 8, 9]
        pc = [i for i in rx if i != 3]
        draw = [i for i in pc if i != 5]
        events, wait = b.analyse(draw, [b.MASK, 7], rx, pc)
        self.assertEqual(wait, {2:1, 4:3, 6:5})
        self.assertEqual(events, dict(no_rx=2, episodes=1, no_analysis=1, no_paint=1,
                                      solid=2, after_rx_gap=3, other=3))

    def test_another_gap_restarts_timer(self):
        ids = [3, 6, 7, 10, 11, 12, 14]
        totals, wait = b.analyse(ids, [3, 12], ids, ids)
        self.assertEqual(totals["episodes"], 2)
        self.assertEqual(wait, {6:1, 7:2, 10:1, 11:2, 14:1})

    def test_never_label_initial_empty_period(self):
        ids = [3, 9, 10]
        totals, wait = b.analyse(ids, [], ids, ids)
        self.assertEqual(wait, {})
        self.assertEqual(totals["other"], 3)
        self.assertIsNone(b.omissions({}, ids, set(), {}))

    def test_bad_identity(self):
        ids = [1, 3, 4]
        for a in ([1, 2, 3, 4], [1, 3, 3], [1, 4, 3], [2**32, 3], []):
            with self.assertRaises(ValueError):
                b.analyse(a, [1], ids, ids)
        with self.assertRaises(ValueError):
            b.analyse(ids, [3, 1], ids, ids)
        with self.assertRaises(ValueError):
            b.assess("../trial.json")

    def test_exact_boundary(self):
        self.assertEqual(b.floors([i/40 for i in range(800)], 20.), [800, 40., 40, 400])

    @staticmethod
    def add(obj, i, state, reason=None):
        f = dict(frame_id=i, seconds=0., crc32=300+i)
        solid = dict(state=state, reason=reason)
        if state=="live":
            solid.update(frame=i, crc=f["crc32"], box=dict(fresh=True, method="facet_pair",
                         corners=[[0., 1., 2.]]*8, dims=[2., 3., 4.], volume_cm3=.024))
        obj.result(f, dict(solid=solid), (.1,.2,.3,.4,.5,.6,.7))

    def test_instrumentation_leaves_original_profile_unchanged(self):
        original, profile = p.Base(), p.Profile()
        for obj in (original, profile):
            for i, state, reason in ((2,"waiting","unknown text"),(3,"live",None),
                    (4,"lost","nearer_occlusion"),(5,"discovering","nearer_occlusion"),
                    (6,"checking","settling"),(7,"live",None)):
                self.add(obj, i, state, reason)
        trace = profile.scalar_trace()
        self.assertEqual({k:v for k,v in trace.items() if k!="decision_v20"}, original.scalar_trace())
        self.assertNotIn("unknown text", str(trace))
        self.assertEqual(b.omissions(trace, [2,3,4,5,6,7], {3,7}, {5:1,6:2}),
                         {"other/waiting":1, "other/lost/nearer_occlusion":1,
                          "after_rx_gap/discovering":1, "after_rx_gap/checking/settling":1})
        for key, value in (("packed","00"), ("schema",0), ("reasons",[]), ("packed","ff"*6)):
            bad = deepcopy(trace)
            bad["decision_v20"][key] = value
            with self.assertRaises(ValueError):
                p.verified(bad)
        trace["cuboid"].pop()
        with self.assertRaises(ValueError):
            p.verified(trace)
        profile.decisions.pop()
        with self.assertRaises(ValueError):
            profile.scalar_trace()

    def test_original_rejection_still_throws(self):
        ob = p.Profile()
        with self.assertRaises(ValueError):
            ob.result({"frame_id":5, "crc32":3}, {"solid":{"state":"live"}}, (0.,))
        self.assertFalse(ob.pc)
        self.assertFalse(ob.decisions)


if __name__=="__main__":
    unittest.main()
