"""Fabricated scalar clocks only. All times are exact binary fractions of a second."""
import unittest

from resume import Stamp, budget, stamps, transition


UNIT = 1. / 1024
P = 25 * UNIT


def reported(ticks):
    return round(ticks * 1000 / 1024, 4)


def fixture(n, *, first=39, handoff=12, read=5, track=8):
    rows = []
    for i in range(n):
        due = (i + 1) * P
        start = rows[-1].taken if i else 0.
        ready = start + read * UNIT
        arrived = max(due, ready)
        taken = max(arrived, rows[-1].post if i else 0.)
        post = taken + (handoff if i else first) * UNIT
        rows.append(Stamp(i + 1, due, start, ready, arrived, taken, post - UNIT,
                          post, taken + track * UNIT, 5 * UNIT))
    return rows


class Resume(unittest.TestCase):
    def test_equal_miss_counts_different_causes(self):
        late = list(range(1, 57))
        posts = budget(fixture(56, handoff=26), P, late)
        reads = budget(fixture(56, read=25), P, late)
        witness = budget(fixture(56, first=12, track=26), P, late)
        self.assertEqual([posts["late"], reads["late"], witness["late"]], [56] * 3)
        self.assertEqual(posts["transitions_ms"]["read"], 0.)
        self.assertEqual(posts["transitions_ms"]["post_over"], reported(68))
        self.assertEqual(reads["transitions_ms"]["read"], reported(54 * 13))
        self.assertEqual(reads["transitions_ms"]["repaid"], reads["transitions_ms"]["read"])
        self.assertEqual(witness["track_only"], 56)
        self.assertEqual(witness["peak_pickup"]["pickup_ms"], 0.)
        self.assertEqual(witness["previous_track_pending"], 55)
        self.assertEqual(witness["largest_track_overlap_ms"][1], reported(1))
        self.assertEqual(witness["largest_track_tail_ms"][1], reported(25))

    def test_one_stall_is_not_a_sustained_stall(self):
        rows = fixture(56)
        result = budget(rows, P, [1, 2])
        self.assertEqual(result["transitions_ms"]["post_over"], reported(14))
        self.assertEqual(result["transitions_ms"]["repaid"], reported(14))
        self.assertEqual(rows[3].taken, rows[3].due)

    def test_uncovered_suffix_only(self):
        a, b = fixture(2)
        b = b._replace(start=a.post + UNIT, ready=a.post + 3*UNIT,
                       arrived=a.post + 6*UNIT, taken=a.post + 10*UNIT,
                       track=a.post + 18*UNIT, decision=a.post + 21*UNIT,
                       post=a.post + 22*UNIT)
        flow = transition(a, b)
        self.assertEqual(tuple(x / UNIT for x in flow), (14, 0, 1, 2, 3, 4))
        # Even an entire period of preparation disappears under the longer post.
        a, b = fixture(2, read=25)
        self.assertEqual(transition(a, b).read, 0.)

    def test_independently_running_receiver_is_not_the_one_slot_replay(self):
        _, a, b = fixture(3)
        # The previous pickup was late. A free-running receiver could have
        # started by the previous due time. Source.submit() could not.
        self.assertGreater(a.taken, a.due)
        with self.assertRaisesRegex(ValueError, "sequence_or_order"):
            transition(a, b._replace(start=a.due))

    def test_exact_boundary_and_corruption(self):
        a, b = fixture(2, first=25, handoff=25)
        self.assertEqual(budget([a, b], P, [])["late"], 0)
        for bad in (b._replace(start=a.taken - UNIT), b._replace(seq=3),
                    b._replace(observer=P), b._replace(track=float("nan"))):
            with self.assertRaises(ValueError):
                budget([a, bad], P, [])
        with self.assertRaisesRegex(ValueError, "deadline_mismatch"):
            budget([a, b], P, [1])

    def test_stamp_reconstruction(self):
        rows = fixture(4)
        doc = dict(journal=dict(entered_s=P, wire_s=[(r.start, r.arrived) for r in rows],
                               posted_s=[r.post for r in rows], decisions_s=[r.decision for r in rows],
                               track_done=[(r.seq, r.track) for r in rows],
                               observer_ms=[r.observer * 1000 for r in rows]),
                   playback=dict(pipeline=dict(period_s=P, max_ahead=1,
                                               queue_ms=[(r.taken - r.arrived)*1000 for r in rows],
                                               preparation_ms=[(r.ready - r.start)*1000 for r in rows])))
        self.assertEqual(list(stamps(doc)), rows)
        doc["playback"]["pipeline"]["max_ahead"] = 2
        with self.assertRaisesRegex(ValueError, "missing_one_slot_clock"):
            list(stamps(doc))


if __name__ == "__main__":
    unittest.main()
