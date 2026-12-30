"""Small synthetic receiver tests. No images, files, DLL or external transport."""

from collections import Counter
from copy import deepcopy
from dataclasses import replace
from hashlib import sha256
import json
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest import TestCase, main
from unittest.mock import patch
from weakref import ref
from zlib import crc32

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "software/host_pc"))
from geometry_v11.v20 import constrained, hd_probe, trackproof as tp, wire
from geometry_v11.v20.auto_pose.timeline import Request
from geometry_v11.v20.early_review import EarlyBook
from geometry_v11.v20.requested.book import CaptureBook
from geometry_v11.v20.trackproof import contract, packed


SHAPE = (4, 4)
PROFILE = wire.Profile(0x06000001, 1, 0x11223344, False, ("127.0.0.1", 43210))
CAM = dict(
    width=4, height=4, fx=3.0, fy=3.0, baseline_mm=30.0, cx=2.0, cy=2.0, d_cx=0.0
)
BIND = dict(source="a" * 64, grid_sha="b" * 64)
FLAGS = dict(confirmed=True, same_support=True)


def input_rows(generation, *, repeat_eye=False):
    """Exercise the real bind, re-open, eye hash, sender CRC and receipt logic."""
    first = 11 + 111 * (generation - 1)
    base = first * contract.PERIOD / 27e6
    release = base + 2.16
    burst, marks, tail = [], [], []
    for i in range(11):
        seq = first + i
        stamp = seq * contract.PERIOD / 27e6
        eye = 2 * (11 * (generation - 1) + i)
        p = np.zeros(SHAPE, wire.DTYPE)
        p["raw_left"] = 0 if repeat_eye and not i else eye
        p["raw_right"] = eye + 1
        p["disp_q"] = 1000 + seq
        p["left"] = 17 * i
        p["conf"] = 2
        raw = np.frombuffer(p.tobytes(), wire.DTYPE).reshape(SHAPE)
        q, flags, luma = (raw[k].copy() for k in ("disp_q", "conf", "left"))
        mask = wire.reliable(q, flags)
        for a in (q, flags, luma, mask):
            a.flags.writeable = False
        frame = wire.Frame(
            PROFILE,
            seq,
            round(seq * contract.PERIOD),
            0,
            865,
            865,
            0,
            0,
            0,
            647333,
            stamp,
            stamp + 0.004,
            0,
            q,
            flags,
            mask,
            luma,
            None,
        )
        live = replace(frame, crc=contract.live_crc(frame))
        if i < 8:
            marks.append(tp.mark(live))
            burst.append(
                replace(
                    live,
                    pixels=raw,
                    crc=crc32(raw),
                    first_s=release,
                    complete_s=release,
                )
            )
        else:
            tail.append(live)
    native = [f.crc for f in burst]
    receipt = dict(
        generation=generation,
        fence=first - 1,
        first=first,
        last=first + 7,
        arm_s=base,
        first_packet_s=release,
        wire_end_s=release,
        seal_s=release,
        decoded_s=release,
        released_s=release,
        observed_end_s=[release] * 8,
        join=dict(live=8, matched=8, complete=1),
        crc=list(native),
    )
    return (burst, marks, tail), dict(
        record=receipt, native_crc=native, live_crc=[f.crc for f in marks + tail]
    )


def add(book, number, *, moving=False, inputs=None):
    args, opts = inputs or input_rows(number)
    first = opts["record"]["first"]
    stop = Request(number, first - 4, first, retired=first + 10 if moving else None)
    book.lock_window(stop, first + 10)
    return book.add(*args, **opts)


class Engine:
    """Return synthetic models and a real sealed Plan. Never hold array references."""

    def __init__(self, mode="ok"):
        self.calls = []
        self.mode = mode

    def prepare(self, first, camera):
        assert len(first) == 8 and all(not f.flags.writeable for f in first)
        i = len(self.calls) + 1
        self.calls.append(i)
        partial = i == 2 and self.mode == "partial"
        return SimpleNamespace(
            initial=dict(id=i),
            ordinary=not partial,
            reason="missing_rim" if partial else "ok",
        )

    def freeze(self, visits, **kwargs):
        assert kwargs == FLAGS and [v.initial["id"] for v in visits] == [1, 2, 3]
        self.calls.append("freeze")
        independent = [
            dict(proposal=v.initial, original_available=v.ordinary, reason=v.reason)
            for v in visits
        ]
        if self.mode == "different_model":
            independent[1]["proposal"] = dict(id=9)
        linked = dict(
            reason="ok",
            stability="ok",
            transfer="ok",
            candidates=[dict(id=i) for i in (21, 22, 23)],
        )
        if self.mode == "transfer":
            linked["transfer"] = "unobserved_scale"
        body = dict(
            cam=CAM,
            independent=independent,
            fits=dict(
                shape=dict(candidates=[dict(id=i) for i in (11, 12, 13)]), linked=linked
            ),
            continuity=dict(
                additional_veto=self.mode == "identity",
                reason="disconnected" if self.mode == "identity" else "ok",
            ),
        )
        payload = json.dumps(body, sort_keys=True).encode()
        code = "f" * 64 if self.mode == "broken" else sha256(payload).hexdigest()
        return constrained.Plan(payload, code)


def without_clocks(reply):
    result = {k: v for k, v in reply.items() if not k.endswith("_ms")}
    if "series_sha" in result["evidence"]:
        proof = dict(result["evidence"])
        seal = proof.pop("series_sha")
        assert seal == tp.digest(proof)
        proof.pop("reviewer")
        result["evidence"] = proof
    return result


class Receiver(TestCase):
    def setUp(self):
        # Tiny dimensions are test-only. Keep both production admission and
        # review paths intact, replacing just the three expensive probes.
        self.mode = "ok"
        self.probes = Counter()

        def point(cam, model):
            self.probes[model["id"]] += 1
            return lambda q, use: probe(model, "old")

        def probe(model, phase):
            bad = (
                (self.mode == phase and model["id"] == 2)
                or model["id"] == 9
                or (self.mode == "linked" and phase == "full" and model["id"] == 23)
            )
            return dict(
                ok=not bad,
                reason="conflict" if bad else "ok",
                supported=[1, 2],
                faces=[],
            )

        def support(model, camera):
            return (lambda q, use: probe(model, "full")), {0: 3, 1: 8, 2: 6}

        def outside(model, camera, sample):
            if self.mode == "border" and model["id"] == 2:
                raise ValueError("edge_conflict")

        for owner, key, value in (
            (contract, "NATIVE", SHAPE),
            (wire, "COUNT", 16),
            (hd_probe, "HD", SHAPE),
            (hd_probe, "prepare_q6", point),
            (constrained.upright.window, "support", support),
            (constrained.solid_evidence, "outside", outside),
        ):
            override = patch.object(owner, key, value)
            override.start()
            self.addCleanup(override.stop)

    def book(self, **opts):
        return EarlyBook(PROFILE, CAM, **BIND, engine=Engine(self.mode), **opts)

    def test_equivalence_and_negative_evidence(self):
        for mode in (
            "ok",
            "old",
            "full",
            "border",
            "linked",
            "identity",
            "transfer",
            "partial",
            "different_model",
        ):
            with self.subTest(mode=mode):
                self.mode = mode
                old = CaptureBook(PROFILE, CAM, **BIND)
                old.engine = Engine(mode)
                fast = self.book()
                for i in (1, 2, 3):
                    self.assertEqual(
                        without_clocks(add(old, i)), without_clocks(add(fast, i))
                    )
                expected = old.solve("extent", **FLAGS)
                actual = fast.solve("extent", **FLAGS)
                self.assertEqual(without_clocks(actual), without_clocks(expected))
                self.assertIs(actual["accepted"], mode == "ok")
                self.assertEqual(actual["evidence"]["reviewer"], "review_once")
                self.assertEqual(expected["evidence"]["reviewer"], "constrained")
                self.assertFalse(actual["current"] or actual["metric_authorized"])

    def test_single_use_and_release(self):
        book = self.book(parallel_identity=True)
        refs = []
        for i in (1, 2, 3):
            reply = add(book, i)
            reply["model"]["id"] = -1
            self.assertEqual(book.visits[-1][1].initial["id"], i)
            refs.extend(ref(a) for frame in book.visits[-1][2] for a in frame.values())
        with self.assertRaisesRegex(ValueError, "explicit_diagnostic_required"):
            book.solve("extent", confirmed=True)
        result = book.solve("extent", **FLAGS)
        self.assertTrue(result["accepted"] and result["evidence"]["parallel_identity"])
        self.assertEqual(self.probes, Counter((1, 2, 3, 11, 12, 13, 21, 22, 23)))
        self.assertTrue(all(r() is None for r in refs))
        self.assertFalse(book._originals)
        self.assertTrue(
            all(
                not v.images and seed is None and not tail
                for v, seed, tail, _ in book.visits
            )
        )
        copy = deepcopy(result)
        result["accepted"] = False
        self.assertEqual(book.solve("extent", **FLAGS), copy)
        self.assertEqual(book.engine.calls, [1, 2, 3, "freeze"])
        times = book.timings()
        json.dumps(times, allow_nan=False)
        self.assertEqual(len(times["visits"]), 3)
        self.assertEqual(
            [s["visit_sha"] for s in times["visits"]], result["evidence"]["visit_sha"]
        )
        self.assertEqual(times["joint"]["series_sha"], result["evidence"]["series_sha"])
        for stop in times["visits"]:
            self.assertAlmostEqual(
                stop["total_ms"],
                sum(
                    stop[k + "_ms"]
                    for k in ("bind", "verify", "prepare", "independent", "finalize")
                ),
            )
        joint = times["joint"]
        self.assertAlmostEqual(
            joint["total_ms"],
            sum(joint[k + "_ms"] for k in ("freeze", "retire", "review", "finalize")),
        )
        times["visits"].clear()
        self.assertEqual(len(book.timings()["visits"]), 3)
        book.cut("expired")
        self.assertFalse(book.outcome or book.visits)
        with self.assertRaises(ValueError):
            book.solve("extent", **FLAGS)

    def test_moving_stop_and_cross_stop_repeat(self):
        book = self.book()
        add(book, 1)
        self.assertEqual(add(book, 2, moving=True)["reason"], "moving_stop")
        self.assertFalse(book._originals)
        self.assertEqual(len(book.visits), 2)
        add(book, 3)
        self.assertEqual(book.solve("extent", **FLAGS), tp._refusal("moving_stop"))
        self.assertEqual(len(book.engine.calls), 2)
        other = self.book()
        add(other, 1, moving=True)
        with self.assertRaisesRegex(ValueError, "duplicate_native_eye"):
            add(other, 2, inputs=input_rows(2, repeat_eye=True))
        self.assertFalse(other.visits or other.engine.calls)

    def test_latched_window_and_cut_during_fit(self):
        book = self.book()
        args, opts = input_rows(1)
        with self.assertRaisesRegex(ValueError, "unverified_window"):
            book.add(*args, **opts)
        self.assertFalse(book.engine.calls)

        book = self.book()
        prepare = book.engine.prepare

        def move_during_fit(*args):
            book.lock_window(Request(2, 118, 122, retired=132), 132)
            return prepare(*args)

        book.engine.prepare = move_during_fit
        self.assertTrue(add(book, 1)["eligible"])
        self.assertFalse(book._originals or book.visits[0][1] or book.visits[0][2])
        book.engine.prepare = prepare
        args, opts = input_rows(2)
        self.assertEqual(book.add(*args, **opts)["reason"], "moving_stop")

        book = self.book()
        prepare = book.engine.prepare

        def withdraw(*args):
            book.cut("withdrawn_at_fit")
            return prepare(*args)

        book.engine.prepare = withdraw
        with self.assertRaisesRegex(ValueError, "cancelled"):
            add(book, 1)
        self.assertEqual(book.abort, "withdrawn_at_fit")
        self.assertFalse(book.visits or book.windows or book._originals)

    def test_unexpected_worker_error_drops_prefix(self):
        book = self.book()
        add(book, 1)

        def failed(*_):
            raise AssertionError("broken_external_worker")

        book.engine.prepare = failed
        with self.assertRaisesRegex(AssertionError, "broken_external_worker"):
            add(book, 2)
        self.assertEqual(book.abort, "worker_interrupted")
        self.assertFalse(book.visits or book._originals or book.windows)

    def test_bad_crc_and_bad_join_never_reach_engine(self):
        for key, reason in (
            ("native_crc", "wrong_sender_native_crc"),
            ("live_crc", "wrong_sender_live_crc"),
            ("join", "missing_ohx1_join"),
            ("raw", "full_frame_crc"),
        ):
            book = self.book()
            args, opts = input_rows(1)
            if key == "join":
                opts["record"]["join"]["matched"] = 7
            elif key == "raw":
                args[0][0] = replace(args[0][0], crc=args[0][0].crc ^ 1)
                opts["record"]["crc"][0] ^= 1
                opts["native_crc"][0] ^= 1
            else:
                opts[key][-1] ^= 1
            with self.assertRaisesRegex(ValueError, reason):
                add(book, 1, inputs=(args, opts))
            self.assertFalse(book.engine.calls or book.visits or book.windows)
            self.assertEqual(book.abort, reason)

    def test_packed_requires_connection_and_uses_checked_reader(self):
        # No filesystem or native code. Only test dispatch and failure propagation.
        with patch.object(
            packed, "connect", side_effect=RuntimeError("missing_reader")
        ):
            with self.assertRaisesRegex(RuntimeError, "missing_reader"):
                self.book(packed=True)
            self.assertFalse(self.book().packed)
        with patch.object(packed, "connect", return_value=None), patch.object(
            packed, "checked_eyes", side_effect=ValueError("wrong_live_crc")
        ):
            book = self.book(packed=True)
            with self.assertRaisesRegex(ValueError, "wrong_live_crc"):
                add(book, 1)
            self.assertFalse(book.visits or book.engine.calls)

    def test_freeze_failure_and_withdrawal(self):
        for mode in ("broken", "withdraw"):
            self.mode = mode
            book = self.book()
            for i in (1, 2, 3):
                add(book, i)
            if mode == "withdraw":
                freeze = book.engine.freeze

                def withdraw(*args, **kw):
                    book.cut("ended")
                    return freeze(*args, **kw)

                book.engine.freeze = withdraw
            with self.assertRaisesRegex(ValueError, "changed_plan|cancelled"):
                book.solve("extent", **FLAGS)
            self.assertEqual(
                book.abort, "ended" if mode == "withdraw" else "changed_plan"
            )
            self.assertFalse(book.visits or book._originals or book.outcome)


if __name__ == "__main__":
    main()
