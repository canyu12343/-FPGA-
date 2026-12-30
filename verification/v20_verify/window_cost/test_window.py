"""Pure scalar unit and regression checks. Mutations are in memory only."""
from bounded import peak, restrict

if __name__ == "__main__":
    restrict()

from math import inf, nextafter
from types import SimpleNamespace
import unittest

from diagnose import compare
from receipts import _decode, read, verify, completions
from windows import classify, window, rows


class Boundaries(unittest.TestCase):
    def test_equal_deadline(self):
        self.assertEqual(classify(1., 1., 1., 1., 1., 1.)[0], "timely")
        late = nextafter(1., inf)
        for post, track, label in ((late, 1., "post_only"), (1., late, "track_only"),
                                   (late, late, "both")):
            self.assertEqual(classify(1., .5, .6, .9, post, track)[0], label)

    def test_inherited_and_source(self):
        def late(previous=None, wire=None):
            return classify(1., 1.2, 1.3, 1.4, 1.4, 1.5, previous, wire)
        self.assertEqual(late((1.1, 1.2)), ("arrival", "previous_take"))
        self.assertEqual(late(wire=(1.1, 1.15)), ("arrival", "read_not_started"))
        self.assertEqual(late(wire=(.9, 1.1)), ("arrival", "read_decode"))
        self.assertEqual(late(wire=(.9, 1.)), ("arrival", "wake"))
        self.assertEqual(late(), ("arrival", "no_start_stamp"))
        self.assertEqual(classify(1., .9, 1.3, 1.4, 1.4, 1.5, (.8, 1.1)),
                         ("queue", "previous_post"))

    def test_minimum_pivot_and_ties(self):
        # One time step above 1, plus 10, rounds to 11. Using a naive
        # half-open interpolated interval would omit the exact 11s tie.
        times = [.5, 1., 1., 11., 11.5, 12.]
        items = [SimpleNamespace(finish=t, missed=False) for t in times]
        full = dict(elapsed_s=12., worst_10s=completions.minimum(times, 12.))
        self.assertEqual(full["worst_10s"]["start_s"], nextafter(1., inf))
        self.assertEqual([r.finish for r in window(items, full)], [11.])

    def test_endpoint_excludes_last(self):
        times = [.1, 1., 10.]
        items = [SimpleNamespace(finish=t, missed=False) for t in times]
        full = dict(elapsed_s=10., worst_10s=completions.minimum(times, 10.))
        self.assertEqual([r.finish for r in window(items, full)], [.1, 1.])


class Receipts(unittest.TestCase):
    def test_wrong_input(self):
        with self.assertRaisesRegex(ValueError, "unknown_receipt"):
            read("../other")
        with self.assertRaisesRegex(ValueError, "receipt_binding"):
            _decode("batch_first", b"{}")

    def test_receipt_controls(self):
        data = read("compact_run2")
        data["receipts"]["complete"]["on_time"] += 1
        with self.assertRaisesRegex(ValueError, "changed_receipts"):
            verify(data, "compact_run2")
        data["receipts"]["complete"]["on_time"] -= 1
        data["journal"]["track_done"].pop()
        with self.assertRaisesRegex(ValueError, "unfinished_tracking"):
            verify(data, "compact_run2")

    def test_pickup_controls(self):
        data = read("compact_run2")
        audit = verify(data, "compact_run2")
        data["journal"]["wire_s"][10][1] += .005
        with self.assertRaisesRegex(ValueError, "wire_order"):
            rows(data, audit)
        data["playback"]["pipeline"]["queue_ms"].pop()
        with self.assertRaisesRegex(ValueError, "pipeline_length"):
            rows(data, audit)

    def test_completed_and_worst(self):
        result = compare()
        for label, a, b, c, d in [("compact_run2", 510, 314, 0, 50),
                                  ("batch_first", 531, 374, 4, 34)]:
            r = result[label]
            self.assertEqual((r["whole"]["timely"], r["worst"]["timely"],
                              r["acceptance"]["linked"], r["whole"]["detail"]["previous_take"]),
                             (a, b, c, d))
            self.assertFalse(r["acceptance"]["passed"])
            for key in ("whole", "worst", "after_third", "third_before_withdrawal"):
                group = r[key]
                self.assertEqual(group["completed"], group["late"]+group["timely"])
                for axis in ("first", "detail", "last", "at_deadline"):
                    self.assertEqual(sum(group[axis].values()), group["late"])
        c = result["compact_run2"]
        self.assertEqual(c["whole"]["longest"], [550, 605])
        self.assertEqual(c["whole"]["run_opening"]["stage"], "post_only")
        self.assertEqual(c["after_third"]["late"], 75)
        self.assertEqual(c["third_before_withdrawal"]["completed"], 66)
        self.assertAlmostEqual(c["third"]["ms_to_last_deadline"]["prepared"], -44.572, places=3)
        self.assertAlmostEqual(result["batch_first"]["third"]["ms_to_last_deadline"]["ready"],
                               176.960, places=3)


if __name__ == "__main__":
    suite = unittest.main(exit=False)
    print("test_peak_MiB", peak())
    raise SystemExit(not suite.result.wasSuccessful())
