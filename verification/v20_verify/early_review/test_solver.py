"""Sealing and cancellation properties of the accelerated three-view solver."""

from pathlib import Path
import sys
from threading import Event, enumerate as threads
from types import SimpleNamespace as Obj
from unittest import TestCase, main
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "software" / "host_pc"))
from geometry_v11.v20 import early_solver as solver, constrained


def visits():
    result = []
    cam = dict(
        fx=1143.0,
        fy=1143.0,
        width=1280,
        height=720,
        baseline_mm=30.4,
        cx=640.0,
        cy=360.0,
        d_cx=0.0,
    )
    for i in range(3):
        result.append(
            Obj(
                cam=cam.copy(),
                signatures=tuple(range(i * 16, i * 16 + 16)),
                initial=None,
                ordinary=False,
                describe=lambda: dict(original_available=False),
            )
        )
    return result


def freeze(v, **kw):
    return solver.freeze(v, confirmed=True, same_support=True, **kw)


class Tests(TestCase):
    def test_identical_refusal_is_not_promoted(self):
        v = visits()
        previous = constrained.freeze(v, confirmed=True, same_support=True)
        for a in (True, False):
            for b in (True, False):
                record = {}
                result = freeze(v, parallel=a, batched=b, stats=record)
                self.assertEqual(result.payload, previous.payload)
                self.assertEqual(result.digest, previous.digest)
                self.assertTrue(result.unpack()["continuity"]["additional_veto"])
                self.assertEqual(record["parallel"], a)
                self.assertEqual(record["batched"], b)

    def test_no_duplicate_or_unwitnessed_inputs(self):
        with self.assertRaises(ValueError):
            freeze(visits()[:2])
        with self.assertRaises(ValueError):
            solver.freeze(visits(), confirmed=False, same_support=True)
        for attr, value in (
            ("signatures", tuple(range(16))),
            ("signatures", tuple(range(18))),
            ("cam", dict(visits()[0].cam, cy=345.0)),
        ):
            v = visits()
            setattr(v[2], attr, value)
            with self.assertRaises(ValueError):
                freeze(v)

    def test_withdrawal_cannot_publish_or_keep_threads(self):
        after = Event()

        def witness(*args):
            after.set()
            return {}

        def stop():
            if after.is_set():
                raise RuntimeError("withdrawn")

        def wait(*args):
            self.assertTrue(after.wait(2))
            return {}

        with patch.object(solver.constrained, "_identity", witness), patch.object(
            solver, "_solve", wait
        ):
            with self.assertRaisesRegex(RuntimeError, "withdrawn"):
                freeze(visits(), checkpoint=stop)
        self.assertFalse(any(t.name.startswith("v20-identity") for t in threads()))

    def test_no_masking_worker_error(self):
        with patch.object(
            solver.constrained, "_identity", side_effect=RuntimeError("bad_witness")
        ):
            with self.assertRaisesRegex(RuntimeError, "bad_witness"):
                freeze(visits())
        self.assertFalse(any(t.name.startswith("v20-identity") for t in threads()))


if __name__ == "__main__":
    main()
