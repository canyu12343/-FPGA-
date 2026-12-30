"""Synthetic events for the scalar protocol; no images, threads or sensors."""
from dataclasses import replace
import unittest

from dispatch import Split, Window, U32, U64
import timing


def window(number=0, tick=0):
    return Window((2, 1, 5, 41, 2, 600),
                  tuple(((number+i) & U32, (tick+i*642512) & U64, 101+i, 201+i, 301+i)
                        for i in range(8)))


def simulate(costs, *, head, lid, handoff=0):
    """A deterministic two-lane clock. Only the formerly idle lid lane pays handoff."""
    key = window()
    s = Split(key, enumerate(costs))
    now, free, pending = head, lid, None

    def done(ticket):
        if ticket.index % 3 == 1:
            s.complete(ticket, key, "skip")
        else:
            s.complete(ticket, key, "hit", (ticket.index, 42))

    def poll():
        nonlocal pending
        if not s.lid_ready:
            s.lid_done(key, key, ok=True)
        elif pending is not None:
            done(pending)
            pending = None

    while True:
        if now >= free:
            poll()
        local, extra = s.next_pair(key)
        if local is None:
            break
        if extra is not None:
            pending, (_, duration) = extra
            free = now+duration+handoff
        ticket, (_, duration) = local
        now += duration
        done(ticket)
    now = max(now, free)
    poll()
    return now, s.finish(key)


class Scheduling(unittest.TestCase):
    def test_reordered_rows_stay_in_source_order(self):
        costs = [60, 5, 10, 20, 25]
        total, result = simulate(costs, head=50, lid=70)
        self.assertEqual(50+sum(costs), 170)
        self.assertEqual(total, 160)
        self.assertEqual(result, [(0, 42), (2, 42), (3, 42)])
        # A poor handoff can make a dominant last row slower, not faster.
        self.assertEqual(simulate([4, 100], head=50, lid=48, handoff=12)[0], 162)
        for n in range(13):
            for lid in (0, 17, 57, 133, 950):
                for handoff in (0, 7):
                    rows = [3+(i*19)%23 for i in range(n)]
                    total, result = simulate(rows, head=17, lid=lid, handoff=handoff)
                    self.assertEqual(result, [(i, 42) for i in range(n) if i%3 != 1])
                    self.assertGreaterEqual(total, lid)

    def test_rollover_and_fresh_stamps(self):
        key = window(U32-2, U64-4000000)
        Split(key, ())
        for column in range(5):
            for value in (key.stamps[1][column], -1, False):
                stamps = [list(r) for r in key.stamps]
                stamps[2][column] = value
                with self.assertRaises(ValueError):
                    Split(replace(key, stamps=tuple(map(tuple, stamps))), ())
        with self.assertRaises(ValueError):
            Split(replace(key, stamps=key.stamps[:-1]), ())

    def test_revoke_after_dispatch_drain_before_reuse(self):
        key = window()
        for i in range(len(key.scope)+1):
            current = None
            if i < len(key.scope):
                scope = list(key.scope)
                scope[i] += 1
                current = replace(key, scope=tuple(scope))
            s = Split(key, range(5))
            self.assertIsNone(s.take("lid", key))
            first = s.take("rim", key)[0]
            s.lid_done(key, key, ok=True)
            second = s.take("lid", key)[0]
            self.assertEqual(len(s.inflight), 2)
            self.assertIsNone(s.take("rim", current))
            self.assertTrue(s.stopped)
            s.complete(second, key, "hit", 5)
            self.assertFalse(s.drained)
            s.complete(first, key, "retired")
            self.assertTrue(s.drained)
            self.assertEqual(s.answers, {})
            self.assertIsNone(s.finish(key))

    def test_late_or_unmatched_replies_never_complete(self):
        key = window()
        for problem in ("index", "lane", "tag", "status", "duplicate"):
            s = Split(key, [1])
            t = s.take("rim", key)[0]
            if problem == "duplicate":
                s.complete(t, key, "hit", 77)
            bad = {"index": replace(t, index=1), "lane": replace(t, lane="lid"),
                   "tag": replace(t, window=window(1))}.get(problem, t)
            with self.assertRaises(RuntimeError):
                s.complete(bad, key, "unknown" if problem == "status" else "hit", 9)
            self.assertTrue(s.stopped)
            self.assertIsNone(s.finish(key))

    def test_lid_and_final_owner_required_even_for_empty_hit_list(self):
        key = window()
        for phase in ("valid", "lost", "lid_error"):
            s = Split(key, [42])
            token, _ = s.take("rim", key)
            s.complete(token, key, "skip")
            self.assertIsNone(s.take("rim", key))
            self.assertIsNone(s.finish(key))
            s.lid_done(key, key, ok=phase != "lid_error")
            result = s.finish(key if phase != "lost" else window(1))
            self.assertEqual(result, [] if phase == "valid" else None)
            self.assertIsNone(s.finish(key))

    def test_invalid_candidate_limit_and_producer_failure(self):
        key = window()
        s = Split(key, range(13))
        for _ in range(12):
            token, _ = s.take("rim", key)
            s.complete(token, key, "skip")
        with self.assertRaises(RuntimeError):
            s.take("rim", key)
        self.assertTrue(s.stopped)

        def cancelled():
            yield 1
            raise RuntimeError("cut")
        s = Split(key, cancelled())
        s.lid_done(key, key, ok=True)
        token = s.take("rim", key)[0]
        with self.assertRaisesRegex(RuntimeError, "cut"):
            s.take("lid", key)
        self.assertFalse(s.drained)
        s.complete(token, key, "hit", 5)
        self.assertTrue(s.drained)
        self.assertIsNone(s.finish(key))
        s = Split(key, cancelled())
        s.lid_done(key, key, ok=True)
        with self.assertRaisesRegex(RuntimeError, "cut"):
            s.next_pair(key)
        self.assertTrue(s.drained)
        self.assertIsNone(s.finish(key))

    def test_both_eyes_and_full_frame_bound_at_join(self):
        key = window()
        for column in (2, 3, 4):
            stamps = [list(r) for r in key.stamps]
            stamps[0][column] += 4096
            other = replace(key, stamps=tuple(map(tuple, stamps)))
            s = Split(key, [0, 1])
            s.lid_done(key, key, ok=True)
            (a, _), (b, _) = s.next_pair(key)
            s.complete(b, key, "hit", 3)
            s.complete(a, key, "hit", 1)
            self.assertEqual(s.next_pair(key), (None, None))
            self.assertIsNone(s.finish(other))
            self.assertTrue(s.stopped)
            self.assertIsNone(s.finish(key))

    def test_cancel_during_candidate_generation(self):
        key = window()
        def rows():
            yield 1
            s.cancel()
            yield 2
        s = Split(key, rows())
        s.lid_done(key, key, ok=True)
        self.assertEqual(s.next_pair(key), (None, None))
        self.assertTrue(s.drained)
        self.assertIsNone(s.finish(key))


class Accounting(unittest.TestCase):
    def test_frozen_case_and_overlap(self):
        text = (timing.HERE/"observed.csv").read_text("ascii")
        rows = timing.read(text)
        result = list(map(timing.budget, rows))
        self.assertEqual(sum(r["before"] == 0 for r in rows), 6)
        self.assertAlmostEqual(result[3]["overlap"], 165.104)
        self.assertAlmostEqual(result[4]["overlap"], 98.395)
        for scenario in ("observed", "no_decode_copy", "same_fit_no_retries", "lid_only", "balanced"):
            self.assertTrue(all(r[scenario] > 500 for r in result), scenario)
        for bad in (text.replace("701.916", "600.0"), text.replace("196.216", "999"),
                    text.replace("701.916", "nan"), text.partition("\n")[2], text+text):
            with self.assertRaises(ValueError):
                timing.read(bad)
