"""The early queue must never double-submit or see a new seal out of order."""

from unittest import TestCase, main
from types import SimpleNamespace as NS

from overlap import Tracker, Stamps


class Target:
    def __init__(self):
        self.log = []
        self.failure = None

    def push(self, f, spans):
        self.log.append((f.seq, spans))


class TestSchedule(TestCase):
    def test_fences(self):
        t = Tracker(Target())
        entries = []
        for n in range(1, 66):
            f = NS(seq=n)
            t.begin(f, entries)
            if n in (4, 24, 43):
                entries.append(NS(first=n + 4))
            seal = n in (18, 38, 57)
            if seal or n > 57:
                self.assertIsNone(t.pending)
            else:
                self.assertIs(t.pending, f)
            t.push(f, "three" if n == 57 else None)
            t.finish_frame()
        self.assertEqual(
            t.log, [(k, "three" if k == 57 else None) for k in range(1, 66)]
        )
        self.assertEqual(t.fences, [18, 38, 57])
        self.assertEqual(t.count, 54)

    def test_different_frame_or_missing_finish(self):
        t = Tracker(Target())
        f = NS(seq=4)
        t.begin(f, [])
        for fn in (
            lambda: t.begin(f, []),
            lambda: t.push(NS(seq=4), None),
            lambda: t.push(f, [0]),
            t.finish_frame,
        ):
            with self.assertRaises(ValueError):
                fn()
        t.failure = "aborted"
        self.assertEqual(t.inner.failure, "aborted")

    def test_close_capture(self):
        log = Stamps()
        log.latest = 17
        log.append({"visit": 1})
        log.latest = None
        log.append({"visit": 2})
        self.assertEqual([t[1] for t in log.history], [17, None])


if __name__ == "__main__":
    main()
