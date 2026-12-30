"""Bounded IPC and rollback checks. All images are synthetic constants."""
from contextlib import contextmanager
from dataclasses import astuple, replace
from pathlib import Path
import sys
import unittest
from time import sleep
from unittest.mock import patch

import numpy as np
import psutil

SUITE = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(SUITE / 'deadline'), str(SUITE / 'early_review')]
import overlap
import test_early as fake
from geometry_v11.v20.geometry_lane import GeometryLane, arena
from geometry_v11.v20.trackproof import contract
from geometry_v11.v20.auto_pose.timeline import Request

CAM = dict(width=1280, height=720, fx=1143., fy=1143., cx=640.,
           cy=360., baseline_mm=30.4, d_cx=0.)


def rows():
    with patch.object(fake, 'SHAPE', contract.NATIVE):
        return fake.input_rows(1)


def room(extra):
    # Reserve 1.5 GiB for other software in addition to the largest working
    # set of this synthetic test. The real 605-frame runner has its own gate.
    for _ in range(18):
        if psutil.virtual_memory().available >= (1536 + extra) * 2**20:
            return
        sleep(1)
    raise RuntimeError('not enough headroom to start synthetic IPC check')


@contextmanager
def lane():
    room(440)
    engine = overlap.Scheduled()
    w = GeometryLane(overlap.Scheduled, engine, dict(profile=fake.PROFILE, cam=CAM, **fake.BIND),
                     cores=psutil.Process().cpu_affinity()[:1], foreground=False)
    pid = w.child.pid
    try:
        yield w
    finally:
        w.close()
        w.close()
        if psutil.pid_exists(pid):
            raise AssertionError('geometry child still running')


class Arena(unittest.TestCase):
    def test_no_extra_fields_or_aliases(self):
        room(290)
        (burst, marks, tail), _ = rows()
        stage = bytearray(arena.CAPACITY)
        meta = arena.put(stage, burst, tail)
        self.assertTrue(all(all(getattr(f, n) is None for n in arena.PLANES) for f in meta))
        out, held = arena.take(stage, meta)
        stage[0] ^= 67
        for x, y in zip(burst + tail, (*out,*held)):
            self.assertEqual(astuple(arena._blank(x)), astuple(arena._blank(y)))
            for n in arena.PLANES:
                a, b = getattr(x,n), getattr(y,n)
                if a is None:
                    self.assertIsNone(b)
                else:
                    self.assertFalse(b.flags.writeable or np.shares_memory(a,b))
                    self.assertTrue(np.array_equal(a,b))
        self.assertTrue(all(not a.full for a in held))
        self.assertEqual(list(map(contract.mark, held)), list(map(contract.mark, tail)))
        with self.assertRaisesRegex(ValueError, 'embedded_pixels'):
            arena.take(stage, [burst[0], *meta[1:]])
        with self.assertRaisesRegex(ValueError, 'arena_size'):
            arena.take(stage, meta[:-1])
        burst[0] = replace(burst[0], q=burst[1].q)
        with self.assertRaisesRegex(ValueError, 'spliced'):
            arena.put(stage, burst, tail)


class Child(unittest.TestCase):
    def test_released_moving_stop(self):
        with lane() as g:
            f = Request(1, 7, 11, retired=21)
            g.lock_window(f, 21)
            f.retired = None
            with self.assertRaisesRegex(ValueError, 'wrong_window'):
                g.lock_window(f, 21)
            args, opts = rows()
            result = g.add(*args, **opts)
            self.assertFalse(result.get('eligible'))
            self.assertFalse(g.timings()['visits'][0]['stationary'])
            self.assertEqual(g.timings()['reviewer'], 'fast_seal')
            self.assertEqual(g.committed, 1)
            self.assertIsNone(result.get('model'))
            with self.assertRaisesRegex(ValueError, 'three_released'):
                g.solve('extent', confirmed=True, same_support=True)
            with self.assertRaisesRegex(ValueError, 'wrong_window'):
                g.lock_window(Request(2,118,122),132)

    def test_wrong_order_cuts(self):
        with lane() as g:
            g.lock_window(Request(1,7,11,retired=21), 21)
            (burst, marks, tail), opts = rows()
            burst[1] = burst[0]
            with self.assertRaisesRegex(ValueError, 'geometry_child_spliced_exposure'):
                g.add(burst, marks, tail, **opts)
            self.assertEqual(g.committed,0)
            self.assertTrue(g.stop.is_set())

    def test_cannot_stage_before_release(self):
        with lane() as g:
            g.lock_window(Request(1,7,11),21)
            with self.assertRaisesRegex(ValueError, 'unreleased_history'):
                g.add((), (), (), record=dict(generation=1, released_s=1e30))
            self.assertEqual(g.stats, [])
            self.assertFalse(g.windows)


if __name__ == '__main__':
    unittest.main()
