"""Short, in-memory pipeline checks using the real source and session clocks."""
from concurrent.futures import ThreadPoolExecutor
from contextlib import redirect_stdout
from io import BytesIO, StringIO
import os
from pathlib import Path
import sys
from threading import current_thread
from time import perf_counter, sleep
from types import SimpleNamespace
from unittest import TestCase, main
from unittest.mock import patch

guard = None
if __name__ == "__main__":
    for key in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS",
                "NUMEXPR_NUM_THREADS", "OPENCV_FOR_THREADS_NUM"):
        os.environ[key] = "1"
    if sys.platform == "win32":
        sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"real_rim"))
        import memory_guard as guard
        guard.LIMIT = 199*guard.MiB
        guard.restrict()
        import psutil
        process = psutil.Process()
        process.cpu_affinity(process.cpu_affinity()[-2:])
        process.nice(psutil.BELOW_NORMAL_PRIORITY_CLASS)

if __package__:
    from . import pipeline
    from .test_packed_replay import b, example, CAM, INITIAL, Decision, inline
else:
    import pipeline
    from test_packed_replay import b, example, CAM, INITIAL, Decision, inline


class Tiny(TestCase):
    def setUp(self):
        self.enterContext(patch.multiple(b.wire, HEIGHT=8, WIDTH=32, COUNT=256))
        self.enterContext(patch.multiple(b.mr, H=8, W=32))
        self.enterContext(patch.object(b.contract, "NATIVE", (8,32)))
        self.enterContext(patch.object(b, "_initial", return_value=INITIAL))
        self.main = current_thread()
        self.seen, self.unpacked, self.checked, self.released = [], [], [], []
        self.count, self.stall = 110, 0
        self.corrupt = self.trailing = self.bad_join = False
        self.rows = [example(k) for k in range(1, self.count+1)]
        self.seals = [str(k)*64 for k in range(3, 8)]
        session, unpack, live_crc = b.Session, b.wire.unpack, b.contract.live_crc

        def info(suite, seal, shard):
            part = 2*b.mr.N
            batch = self.rows[part*shard:part*(shard+1)]
            return dict(cam=CAM, source=seal, grid_sha="2"*64, synthetic=True,
                        physical=False, blind=False, rtl_continuous=False,
                        first_index=part*shard, frame_count=len(batch),
                        native_crc=tuple(r[0].native_crc for r in batch),
                        live_crc=tuple(r[0].live_crc for r in batch))
        def frames(suite, seal, shard):
            part = 2*b.mr.N
            for i in range(part*shard, part*(shard+1)):
                yield i, b.np.frombuffer(self.rows[i][1], b.wire.DTYPE).reshape(8,32), CAM, None
        def slot(i, name):
            self.assertEqual(name, "stream.bin")
            block = self.rows[b.mr.N*i:min(self.count,b.mr.N*(i+1))]
            data = b"".join(r[1] for r in block)
            if current_thread() != self.main:
                if self.corrupt:
                    # Change one raw-right byte, absent from LIVE.
                    data = data[:1]+bytes([data[1]^1])+data[2:]
                if self.trailing:
                    data += b"!"
            return SimpleNamespace(open=lambda mode: BytesIO(data))
        def observe(f, *, available):
            self.assertIs(current_thread(), self.main)
            self.assertEqual(f.seq, len(self.seen)+1)
            self.assertFalse(f.full)
            self.assertLessEqual(f.complete_s, perf_counter())
            self.seen.append(f.seq)
            if f.seq == self.stall:
                # Cause a real overrun. The next deadline must not move.
                sleep(1.6*b.PERIOD)
            if f.seq == 16:
                self.assertTrue(available)
                return Decision(f.seq, "request", pulse=True, active=True)
            return Decision(f.seq, "tracking", active=16 < f.seq < 30)
        def factory(*args, **kwargs):
            engine = session(*args, **kwargs)
            # Keep the actual timeline, admission and history veto. No
            # tracker worker or geometric fit on these tiny motion stubs.
            engine.timeline.selector.observe = observe
            engine.track.push = lambda *args: None
            engine.pool.submit = lambda *a, **kw: inline(engine.pool, *a, **kw)
            accept = engine.still
            def deliver(f, receipt):
                self.assertIs(current_thread(), self.main)
                self.released.append((len(self.seen), f.seq))
                return accept(f, receipt)
            engine.still = deliver
            return engine
        def trace(data, full):
            if full:
                self.assertTrue(current_thread().name.startswith("history"))
                self.assertGreaterEqual(len(self.seen), 16)
                self.unpacked.append(data[0])
            return unpack(data, full)
        def checked(f):
            value = live_crc(f)
            if current_thread().name.startswith("history"):
                self.checked.append(f.seq)
                if self.bad_join:
                    return value ^ 1
            return value
        self.enterContext(patch.multiple(b.mr, info=info, frames=frames, root=lambda _: None,
                                        path=slot, location=lambda _, i: i, digest=lambda s: s,
                                        scope=lambda _, i: (self.seals[i],)))
        self.enterContext(patch.object(b, "Session", factory))
        self.enterContext(patch.object(b.wire, "unpack", trace))
        self.enterContext(patch.object(b.contract, "live_crc", checked))

    def prefix(self):
        return b.Prefix("movie_test", INITIAL, tuple(self.seals), None, CAM, "2"*64,
                        tuple(item for item, _ in self.rows[:self.count]))

    def driver(self):
        prefix = self.prefix()
        return b.Bridge(prefix, b._packed_decoder(prefix), pipeline=b._pipeline())

    def test_full_clock_and_history(self):
        self.stall = 5
        result = b.replay("movie_test", INITIAL, self.seals, pipeline=True)
        self.assertEqual(result["decoder"], b.PIPELINE)
        self.assertEqual(result["reference_roundtrips"], 110)
        self.assertTrue(any(p.endswith("movie_live/pipeline.py") for p in result["versions"]))
        self.assertTrue(any(p.endswith("movie_live/packed_replay.py") for p in result["versions"]))
        self.assertEqual(self.seen, list(range(1,111)))
        self.assertEqual(self.unpacked, list(range(20,28)))
        self.assertEqual(self.checked, self.unpacked)
        self.assertEqual(self.released, [(110, k) for k in self.unpacked])
        self.assertEqual(result["audit"][0]["reason"], "moving_stop")
        self.assertFalse(result["permitted"] or result["metric_authorized"])
        playback = result["playback"]
        detail = playback["pipeline"]
        self.assertEqual(detail["max_ahead"], 1)
        self.assertLessEqual(detail["max_pending_history"], 8)
        self.assertLessEqual(detail["through_decision_hz"], detail["source_hz"])
        self.assertLessEqual(detail["source_hz"], 1./b.PERIOD+1.e-5)
        self.assertEqual(len(detail["preparation_ms"]), 110)
        self.assertIn(5, detail["missed_decisions"])
        self.assertEqual(playback["missed_deadlines"], len(detail["missed_decisions"]))
        self.assertGreater(detail["peak_process"]["working_set_mib"], 0.)
        self.assertGreaterEqual(min(detail["arrival_lag_ms"]), 0.)
        self.assertGreaterEqual(min(detail["queue_ms"]), 0.)
        for i, delta in enumerate(playback["arrival_ms"]):
            self.assertAlmostEqual(delta, 1000*i*b.PERIOD + detail["arrival_lag_ms"][i]
                                   - detail["arrival_lag_ms"][0], places=4)
        print("synthetic 110-frame cadence with a deliberate overrun",
              round(playback["interarrival_hz"], 3), "Hz", detail["timer"],
              "missed", playback["missed_deadlines"], "queued", len(detail["queued_behind_previous"]))

    def test_bad_history_on_unfinished_prefix_fails(self):
        self.count = 20
        self.bad_join = True
        with self.assertRaisesRegex(ValueError, "join_mismatch"):
            self.driver().replay()
        self.assertEqual(self.checked, [20])
        self.assertFalse(self.released)

    def test_reader_rechecks_bytes_and_exhausts_last_slot(self):
        self.count = 1
        self.corrupt = True
        with self.assertRaisesRegex(ValueError, "changed_native_exposure"):
            self.driver().replay()
        self.corrupt, self.trailing = False, True
        with self.assertRaisesRegex(ValueError, "extra_native_exposure"):
            self.driver().replay()
        self.assertEqual(self.seen, [])

    def test_completed_future_still_occupies_only_slot(self):
        self.count = 2
        p = self.prefix()
        with pipeline.Clock() as timer, ThreadPoolExecutor(1) as pool:
            s = pipeline.Source(b, p, b._packed_decoder(p), timer, pool)
            s.submit()
            s.pending.result()
            with self.assertRaisesRegex(ValueError, "pipeline_capacity"):
                s.submit()
            first = s.take()[0]
            s.submit()
            second = s.take()[0]
            self.assertLessEqual(first.taken, second.started)
            self.assertGreaterEqual(second.arrived, second.due)
            with self.assertRaisesRegex(ValueError, "pipeline_capacity"):
                s.submit()

    def test_cli_continuation_and_cross_mode_fence(self):
        self.enterContext(patch.object(b.mr, "N", 1))
        self.enterContext(redirect_stdout(StringIO()))
        reports = {}
        def save(name, key, obj):
            reports[name] = obj
            return "4"*64
        self.enterContext(patch.multiple(b.ledger, output=lambda label, **kw: label,
                                        path=lambda name, _: name, save=save,
                                        frozen=lambda name, _: reports[name]))
        base = ["movie_test", INITIAL]
        self.count = 2
        b.main(base + ["first", self.seals[0], "--pipeline"])
        self.seen.clear()
        self.count = 4
        nxt = base + ["next", *self.seals[:2], "--previous", "first", "4"*64]
        b.main(nxt + ["--pipeline"])
        self.assertEqual(reports["next"]["timeline"][:2], reports["first"]["timeline"])
        with patch.object(b, "preflight", side_effect=AssertionError("late rejection")):
            with self.assertRaisesRegex(ValueError, "previous_decoder"):
                b.main(nxt + ["--packed"])
            with self.assertRaisesRegex(ValueError, "previous_decoder"):
                b.main(nxt)
            key = next(p for p in reports["first"]["versions"] if p.endswith("/pipeline.py"))
            with patch.dict(reports["first"]["versions"], {key: "0"*64}):
                with self.assertRaisesRegex(ValueError, "previous_versions"):
                    b.main(nxt + ["--pipeline"])


if __name__ == "__main__":
    result = main(exit=False).result
    if guard:
        print("peak MiB", guard.peak())
    raise SystemExit(0 if result.wasSuccessful() else 1)
