"""Independent timing ledger with no actor, images, or board access."""

from unittest import TestCase, main
from completions import audit, minimum


def receipt():
    t = 1 / 40.0
    d = [10.0 + i * t for i in range(600)]
    r = [x + 0.005 for x in d]
    done = [[k + 1, x + 0.007] for k, x in enumerate(d)]
    rows = [(k, k > 599, k > 599, "") for k in range(1, 601)]
    return dict(
        synthetic=True,
        physical=False,
        metric_authorized=False,
        nominal_hz=40.0,
        journal=dict(
            entered_s=10.0,
            posted_s=[x + 0.001 for x in r],
            decisions_s=r,
            late_posts=[],
            track_done=done,
            permits=[[600, 1, done[-1][1], d[-1] + 0.010]],
        ),
        playback=dict(
            pipeline=dict(
                period_s=t,
                missed_decisions=[],
                through_decision_hz=600 / (r[-1] - 10.0 + t),
            )
        ),
        hands_free=dict(tracking_error=None),
        decisions=rows,
        permitted=[600],
        joint_permitted=[600],
        comparison=dict(identical=True),
    )


class TestReport(TestCase):
    def test_includes_first_period_and_async_tail(self):
        out = audit(receipt(), n=600)
        self.assertAlmostEqual(out["complete"]["elapsed_s"], 15.007)
        self.assertLess(out["complete"]["on_time_hz"], 40)
        self.assertEqual(out["linked"]["first"], 600)

    def test_stall_not_credited(self):
        data = receipt()
        data["journal"]["track_done"][7][1] += 0.02
        out = audit(data, n=600)
        self.assertEqual(out["complete"]["late"], [8])
        self.assertEqual(out["handoff"]["late"], [])

    def test_abort_missing_frame_and_missing_permit(self):
        for cut in ("track_done", "permits", None):
            data = receipt()
            if cut:
                data["journal"][cut].pop()
            else:
                data["hands_free"]["tracking_error"] = "motion_backlog"
            with self.assertRaises(ValueError):
                audit(data, n=600)

    def test_tied_edges(self):
        self.assertEqual(minimum([0, 1, 2, 3, 4], 4, 1)["count"], 1)
        self.assertEqual(minimum([0, 1, 2, 4], 4, 1)["count"], 0)
        self.assertEqual(minimum([], 10)["count"], 0)


if __name__ == "__main__":
    main()
