"""Synthetic Win64 records and process handles. No real affinity changes or replay."""
from contextlib import ExitStack
import struct
import unittest

from core_split import Binding, NORMAL, decode, partition


def record(mask, rank=0, *, size=48, count=1, group=0, kind=0):
    row = bytearray(48)
    struct.pack_into("<II", row, 0, kind, size)
    row[8] = int(mask.bit_count() > 1)
    row[9] = rank
    struct.pack_into("<H", row, 30, count)
    struct.pack_into("<QH", row, 32, mask, group)
    return bytes(row)


MASKS = [(1 << i) | (1 << (8 + i)) for i in range(6)]
SYSTEM = sum(MASKS)
RAW = b"".join(record(m) for m in reversed(MASKS))


def plan(allowed=SYSTEM):
    return partition(decode(RAW, SYSTEM), allowed)


class Process:
    def __init__(self, cpus, priority=NORMAL):
        self.cpus = list(cpus)
        self.priority = priority
        self.writes = []
        self.fault = False

    def cpu_affinity(self, cpus=None):
        if cpus is not None:
            self.cpus = list(cpus)
            self.writes.append(self.cpus)
            if self.fault:
                self.fault = False
                raise OSError("interrupted_setter")
        return list(self.cpus)

    def nice(self):
        return self.priority


class TestTopology(unittest.TestCase):
    def test_nonadjacent_siblings_and_partial_inheritance(self):
        allowed = [0, 2, 3, 4, 8, 9, 11]
        p = plan(sum(1 << i for i in allowed))
        self.assertEqual(p["geometry"], [3, 9, 11])
        self.assertEqual(p["live"], [0, 2, 4, 8])
        self.assertEqual(sorted(p["live"] + p["geometry"]), allowed)
        self.assertEqual([r["owner"] for r in p["physical"]],
                         ["live", "geometry", "live", "geometry", "live"])
        for row in p["physical"]:
            self.assertFalse(set(row["siblings"]) & set(p["geometry"])
                             and set(row["siblings"]) & set(p["live"]))

    def test_hybrid_and_high_bit(self):
        masks = [1, 2, 4, 8, 1 << 63]
        raw = b"".join(record(m, i) for i, m in enumerate(masks))
        p = partition(decode(raw, sum(masks)), sum(masks))
        self.assertEqual(p["live"], [0, 2, 63])
        self.assertEqual(p["geometry"], [1, 3])
        self.assertEqual(p["physical"][0]["siblings"], [63])

    def test_bad_layout_missing_or_shared_cores(self):
        for bad in (b"", record(0), record(1, group=1), record(1, count=2),
                    record(1, size=64), record(1, kind=1), record(2),
                    record(1) + record(1), record(1)[:-1]):
            with self.assertRaises(ValueError):
                decode(bad, 1)
        with self.assertRaisesRegex(ValueError, "five_physical"):
            plan(sum(MASKS[:4]))  # eight logical CPUs on four physical cores
        with self.assertRaisesRegex(ValueError, "affinity_partition"):
            plan(SYSTEM | (1 << 63))
        with self.assertRaisesRegex(ValueError, "shared_physical"):
            partition([(0, m) for m in MASKS] + [(0, 1)], SYSTEM)


class TestBinding(unittest.TestCase):
    def setUp(self):
        self.plan = plan()
        self.host = Process(self.plan["original"], 0x4000)
        self.job = Process(self.plan["geometry"])
        self.ready = dict(cores=self.job.cpu_affinity(), priority=NORMAL, threads=1)
        self.split = Binding(self.host, self.plan, True)

    def test_foreground_and_restoration_after_error(self):
        closing = []
        with self.assertRaisesRegex(RuntimeError, "replay_error"):
            with ExitStack() as stack:
                stack.callback(self.split.restore)
                stack.callback(lambda: closing.append(self.host.cpu_affinity()))
                self.split.bind(self.job, self.ready)
                try:
                    self.host.priority = NORMAL
                    self.assertEqual(self.split.verify()["live"]["cores"], self.plan["live"])
                    self.job.cpus.append(self.plan["live"][0])
                    with self.assertRaisesRegex(ValueError, "affinity_mismatch"):
                        self.split.verify()
                    raise RuntimeError("replay_error")
                finally:
                    self.host.priority = 0x4000
        self.assertEqual(closing, [self.plan["live"]])
        self.assertEqual(self.host.writes, [self.plan["live"], self.plan["original"]])
        self.assertEqual(self.split.audit["initial"], self.split.audit["restored"])

    def test_incomplete_setter_restores_parent(self):
        self.host.fault = True
        with self.assertRaises(OSError), ExitStack() as stack:
            stack.callback(self.split.restore)
            self.split.bind(self.job, self.ready)
        self.assertEqual(self.host.cpus, self.plan["original"])

    def test_no_foreground_change(self):
        s = Binding(self.host, self.plan, False)
        with ExitStack() as stack:
            stack.callback(s.restore)
            s.bind(self.job, self.ready)
            self.assertEqual(s.verify()["live"]["priority"], 0x4000)
        self.assertEqual(s.audit["restored"], s.audit["initial"])

    def test_parent_shrank_during_preflight(self):
        self.assertEqual(self.split.spawn_cpus(), self.plan["geometry"])
        self.host.cpus = self.plan["live"]
        with self.assertRaisesRegex(ValueError, "affinity_mismatch"):
            self.split.spawn_cpus()
        self.assertFalse(self.host.writes)

    def test_refuse_false_ready_and_unexpected_priority(self):
        for bad in (dict(cores=self.plan["live"]), dict(priority=0x80), dict(threads=2)):
            with self.assertRaises(ValueError):
                self.split.bind(self.job, {**self.ready, **bad})
        self.job.cpus = self.plan["live"]
        with self.assertRaisesRegex(ValueError, "affinity_mismatch"):
            self.split.bind(self.job, self.ready)
        self.host.priority = 0x80
        with self.assertRaisesRegex(ValueError, "priority_mismatch"):
            Binding(self.host, self.plan, False)
        self.assertFalse(self.host.writes)


if __name__ == "__main__":
    unittest.main()
