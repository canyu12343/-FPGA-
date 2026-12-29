"""Single-core, synthetic RAM tests. python -B -X utf8 test_packed_replay.py -v"""
from concurrent.futures import Future, ThreadPoolExecutor
from contextlib import redirect_stdout
from hashlib import sha256
from io import BytesIO, StringIO
import os
from pathlib import Path
import runpy
import sys
from time import perf_counter
from types import SimpleNamespace
from unittest import TestCase, main
from unittest.mock import patch
from zlib import crc32

guard = None
if __name__ == "__main__":
    for key in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS",
                "NUMEXPR_NUM_THREADS", "OPENCV_FOR_THREADS_NUM"):
        os.environ[key] = "1"
    if sys.platform == "win32":
        sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"real_rim"))
        import memory_guard as guard
        guard.LIMIT = 199*guard.MiB
        guard.restrict()
        import psutil
        process = psutil.Process()
        process.cpu_affinity(process.cpu_affinity()[:1])
        process.nice(psutil.IDLE_PRIORITY_CLASS)

if __package__:
    from . import bridge as b, packed_replay as packed
else:
    import bridge as b
    import packed_replay as packed

np, wire = b.np, b.wire
from geometry_v11.v20.auto_pose import Decision

CAM = dict(width=1280, height=720, fx=1150., fy=1150., cx=640., cy=360.,
           baseline_mm=30., d_cx=.2)
INITIAL = "1"*64


def example(k):
    image = np.empty((wire.HEIGHT, wire.WIDTH), wire.DTYPE)
    image["raw_left"] = k
    image["raw_right"] = k+120
    image["conf"].flat = np.arange(256, dtype="u1")
    image["left"].flat = np.arange(256, dtype="u1")[::-1]
    image["right"] = k+3
    image["disp_q"].flat = [0, 1, 65535, 6143, 64+k, 1024, 4096, 7]
    data = image.tobytes()
    return b.Exposure(k, crc32(data), crc32(b.mr.codec.live(image)), sha256(data).digest()), data


def inline(pool, work, *args, **kwargs):
    """Do not start a solver thread for the deliberately vetoed tiny visit."""
    answer = Future()
    answer.set_result(work(*args, **kwargs))
    return answer


class Small(TestCase):
    def setUp(self):
        self.enterContext(patch.multiple(wire, HEIGHT=8, WIDTH=32, COUNT=256))
        self.enterContext(patch.multiple(b.mr, H=8, W=32))
        self.enterContext(patch.object(b.contract, "NATIVE", (8, 32)))
        self.enterContext(patch.object(ThreadPoolExecutor, "submit", inline))
        self.enterContext(patch.object(b, "_initial", return_value=INITIAL))
        self.data = [example(1)]
        self.reads = []

        def slot(number, filename):
            self.assertEqual(filename, "stream.bin")
            start = number*b.mr.N
            def open_bytes(mode):
                self.assertEqual(mode, "rb")
                self.reads.append(number)
                return BytesIO(b"".join(row[1] for row in self.data[start:start+b.mr.N]))
            return SimpleNamespace(open=open_bytes)

        self.enterContext(patch.multiple(b.mr, root=lambda _: None,
                                         location=lambda _, i: i, path=slot))

    def prefix(self):
        return b.Prefix("movie_test", INITIAL, ("a"*64,), None, CAM, "2"*64,
                        tuple(item for item, _ in self.data))

    def test_all_flags_luma_and_native_boundaries(self):
        item, data = self.data[0]
        for accept in (False, True):
            decode = packed.Decoder(b, self.prefix())
            original = b.decode(item, data, accept, perf_counter())
            with patch.object(b.mr.codec, "live", side_effect=AssertionError("repack")):
                projected = decode(item, data, accept, perf_counter())
            self.assertEqual(projected[1] is not None, accept)
            for ref, got in zip(original, projected, strict=True):
                if ref is None:
                    continue
                for attr in (*b.contract.FIELDS, "profile", "crc", "full"):
                    self.assertEqual(getattr(ref, attr), getattr(got, attr))
                self.assertGreaterEqual(got.complete_s, got.first_s)
                for key in ("q", "conf", "trusted", "preview", "pixels"):
                    left, right = getattr(ref, key), getattr(got, key)
                    if left is None:
                        self.assertIsNone(right)
                        continue
                    self.assertEqual((left.shape, left.dtype, left.strides, left.tobytes()),
                                     (right.shape, right.dtype, right.strides, right.tobytes()))
                    self.assertFalse(right.flags.writeable)
                    if not got.full:
                        self.assertFalse(np.shares_memory(right, np.frombuffer(data, "u1")))
                b.contract.validate_planes(got)
        self.assertEqual(b.contract.live_crc(projected[1]), item.live_crc)

    def test_preflight_live_crc_and_illegal_native(self):
        item, data = self.data[0]
        self.data[0] = b.replace(item, live_crc=item.live_crc ^ 1), data
        with self.assertRaisesRegex(ValueError, "live_crc"):
            packed.Decoder(b, self.prefix())
        image = np.frombuffer(data, wire.DTYPE).copy()
        image["disp_q"][0] = 6144
        bad = image.tobytes()
        self.data[0] = b.replace(item, native_crc=crc32(bad), sha=sha256(bad).digest()), bad
        with self.assertRaisesRegex(ValueError, "illegal_code"):
            packed.Decoder(b, self.prefix())

    def test_after_audit_swapped_bytes_and_trailing_data(self):
        prefix = self.prefix()
        decode = packed.Decoder(b, prefix)
        item, data = self.data[0]
        # Change an untransmitted right-eye byte. LIVE CRC alone cannot see it.
        altered = np.frombuffer(data, wire.DTYPE).copy()
        altered["right"][0] ^= 1
        self.assertEqual(crc32(b.mr.codec.live(altered)), item.live_crc)
        for replacement in (altered.tobytes(), data[:-1]):
            self.data[0] = item, replacement
            with self.assertRaisesRegex(ValueError, "changed_native_exposure"):
                b.Bridge(prefix, decoder=decode).replay()
        self.data[0] = item, data+b"!"
        with self.assertRaisesRegex(ValueError, "extra_native_exposure"):
            packed.Decoder(b, prefix)
        self.data[0] = item, data
        with self.assertRaisesRegex(ValueError, "unverified_or_reordered"):
            decode(b.replace(item), data, False, perf_counter())
        with self.assertRaisesRegex(ValueError, "incomplete_live_projection"):
            decode.summary()

    def test_public_replay_real_clock_session_history_and_last_witness_veto(self):
        # Only the optical detector is scripted. Session alone requests the
        # history. The last of three LIVE witnesses withdraws the stop.
        self.data = [example(i) for i in range(1, 111)]
        seals = [str(i)*64 for i in range(3, 8)]
        def info(suite, seal, shard):
            start = 22*shard
            group = self.data[start:start+22]
            return dict(cam=CAM, source=seal, grid_sha="2"*64, synthetic=True,
                        physical=False, blind=False, rtl_continuous=False,
                        first_index=start, frame_count=len(group),
                        native_crc=tuple(r[0].native_crc for r in group),
                        live_crc=tuple(r[0].live_crc for r in group))
        def frames(suite, seal, shard):
            for i in range(22*shard, 22*shard+22):
                yield i, np.frombuffer(self.data[i][1], wire.DTYPE).reshape(8,32), CAM, None
        digest = b.mr.digest
        self.enterContext(patch.multiple(b.mr, info=info, frames=frames,
                                        scope=lambda _, g: (seals[g],),
                                        digest=lambda path: path if type(path) is str else digest(path)))
        session, unpack, decode = b.Session, wire.unpack, b.decode
        still, seen = [], []
        def observe(f, *, available):
            seen.append(f.seq)
            self.assertFalse(f.full)
            if f.seq == 16:
                self.assertTrue(available)
                return Decision(f.seq, "request", pulse=True, active=True)
            return Decision(f.seq, "tracking", active=16 < f.seq < 30)
        def factory(*args, **options):
            self.assertEqual(self.reads, list(range(10)))
            engine = session(*args, **options)
            engine.timeline.selector.observe = observe
            engine.track.push = lambda *args: None
            return engine
        def trace(payload, full):
            if full:
                still.append((len(seen)+1, payload[0]))
            else:
                self.assertEqual(seen, [])
            return unpack(payload, full)
        with patch.object(b, "Session", factory), patch.object(wire, "unpack", trace):
            result = packed.replay("movie_test", INITIAL, seals)
        self.assertEqual(self.reads, list(range(10))*2)
        self.assertEqual(seen, list(range(1,111)))
        self.assertEqual(still, [(k,k) for k in range(20,28)])
        self.assertEqual(result["delivered"], [
            dict(generation=1, issued=16, first=20, last_live=30, released=110)])
        self.assertEqual(result["audit"][0]["reason"], "moving_stop")
        self.assertFalse(result["metric_authorized"] or result["permitted"])
        self.assertEqual(result["reference_roundtrips"], 110)
        self.assertGreaterEqual(result["playback"]["total_s"], 109*b.PERIOD)
        self.assertIs(b.decode, decode)

    def test_cli_as_main_and_both_previous_modes(self):
        # Every file-like object, including both old and new receipts, lives
        # in RAM. Use the actual script entry so __main__ must not re-import
        # bridge and manufacture a second set of Exposure / Prefix classes.
        from geometry_v11.v20 import requested
        self.data = [example(k) for k in range(1, 5)]
        seals = ["a"*64, "b"*64]
        recorded = {}
        slot, session = b.mr.path, b.Session
        def info(suite, seal, shard):
            group = self.data[2*shard:2*shard+2]
            return dict(cam=CAM, source=seal, grid_sha="2"*64, synthetic=True,
                        physical=False, blind=False, rtl_continuous=False,
                        first_index=2*shard, frame_count=2,
                        native_crc=tuple(r[0].native_crc for r in group),
                        live_crc=tuple(r[0].live_crc for r in group))
        def frames(suite, seal, shard):
            for i in range(2*shard, 2*shard+2):
                yield i, np.frombuffer(self.data[i][1], wire.DTYPE).reshape(8,32), CAM, None
        def factory(*args, **kwargs):
            engine = session(*args, **kwargs)
            engine.timeline.selector.observe = lambda f, **kw: Decision(f.seq, "tracking")
            engine.track.push = lambda *args: None
            return engine
        def save(name, filename, report):
            self.assertEqual(filename, "live.json")
            self.assertNotIn(name, recorded)
            recorded[name] = report
            return "d"*64
        def frozen(name, digest):
            self.assertEqual(digest, "d"*64)
            return recorded[name]
        self.enterContext(patch.multiple(
            b.mr, N=1, info=info, frames=frames, digest=lambda v: v,
            scope=lambda _, i: (seals[i],),
            path=lambda p, k: INITIAL if k == "start.json" else slot(p, k)))
        self.enterContext(patch.multiple(
            b.ledger, path=lambda name, filename: name, output=lambda name, **kw: name,
            save=save, frozen=frozen))
        self.enterContext(patch.object(requested, "Session", factory))
        self.enterContext(patch.object(b, "Session", factory))
        self.enterContext(redirect_stdout(StringIO()))
        base = ["movie_test", INITIAL]
        first = base + ["first", seals[0], "--packed"]
        command = str(Path(b.__file__).resolve())
        with patch.dict(sys.modules), patch.object(sys, "path", sys.path.copy()), \
                patch.object(sys, "argv", [command, *first]):
            sys.modules.pop("bridge", None)
            runpy.run_path(command, run_name="__main__")
            self.assertNotIn("bridge", sys.modules)
        tail = ["--previous", "first", "d"*64]
        b.main(base + ["next", *seals, "--packed", *tail])
        b.main(base + ["plain", seals[0]])
        key = (b.HERE/"packed_replay.py").relative_to(b.ledger.ROOT).as_posix()
        self.assertEqual(recorded["first"]["decoder"], b.PACKED)
        self.assertEqual(recorded["next"]["previous"], tail[1:])
        self.assertEqual(recorded["next"]["reference_roundtrips"], 4)
        self.assertEqual(recorded["plain"]["decoder"], b.REFERENCE)
        self.assertEqual(recorded["plain"]["timeline"], recorded["first"]["timeline"])
        self.assertNotIn("reference_roundtrips", recorded["plain"])
        self.assertNotIn(key, recorded["plain"]["versions"])
        self.assertIn(key, recorded["first"]["versions"])
        # Do not spend a movie preflight or create a new output on failure.
        more = base + ["bad", *seals]
        with patch.object(b, "preflight", side_effect=AssertionError("late rejection")):
            with self.assertRaisesRegex(ValueError, "previous_decoder"):
                b.main(more + tail)
            with self.assertRaisesRegex(ValueError, "previous_decoder"):
                b.main(more + ["--packed", "--previous", "plain", "d"*64])
            old = recorded["first"]
            with patch.dict(old["versions"], {key: "0"*64}):
                with self.assertRaisesRegex(ValueError, "previous_versions"):
                    b.main(more + ["--packed", *tail])
            with patch.dict(old, timeline=[]):
                with self.assertRaisesRegex(ValueError, "incomplete_previous_timeline"):
                    b.main(more + ["--packed", *tail])
        self.assertNotIn("bad", recorded)


class OneFrame(TestCase):
    def test_single_synthetic_hd_projection(self):
        item, data = example(1)
        ref, _ = b.decode(item, data, False, perf_counter())
        timings = [[], []]
        for i in range(4):
            for j in (i % 2, 1-i % 2):
                start = perf_counter()
                # Both paths start AFTER the unchanged stream read and SHA.
                frame, _ = (packed._project(b, item, data, False, start) if j
                            else b.decode(item, data, False, start))
                timings[j].append((perf_counter()-start)*1000.)
                for key in ("q", "conf", "trusted", "preview"):
                    self.assertTrue(np.array_equal(getattr(ref, key), getattr(frame, key)))
                del frame
        print("single HD frame decode-only medians (ms)", np.median(timings, axis=1).round(3))


if __name__ == "__main__":
    result = main(exit=False).result
    if guard:
        print("peak MiB", guard.peak())
    raise SystemExit(0 if result.wasSuccessful() else 1)
