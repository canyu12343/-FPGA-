"""No source files, RTL run, socket, camera, or registered camera profile."""
from hashlib import sha256
from io import BytesIO
import json
from pathlib import Path
import sys
from time import perf_counter
from unittest import TestCase, main
from unittest.mock import patch
from zlib import crc32

if __name__ == "__main__" and sys.platform == "win32":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"real_rim"))
    import memory_guard
    memory_guard.LIMIT = 240*memory_guard.MiB
    memory_guard.restrict()

import bridge as b
from bridge import mr, np, wire
from geometry_v11.v20.auto_pose import Decision

CAM = dict(width=1280, height=720, fx=1150., fy=1150., cx=640., cy=360.,
           baseline_mm=30., d_cx=.2)
INITIAL, GRID = "1"*64, "2"*64


def exposure(k):
    raw = np.zeros((wire.HEIGHT, wire.WIDTH), wire.DTYPE)
    raw["raw_left"] = k
    raw["raw_right"] = k+120
    raw["left"] = np.arange(wire.WIDTH, dtype="u1")*17
    raw["disp_q"] = 64+k
    raw["disp_q"][0, :2] = [0, 65535]
    raw["conf"][0, :8] = [0, 16, 2, 18, 128, 144, 130, 255]
    data = raw.tobytes()
    item = b.Exposure(k, crc32(data), crc32(mr.codec.live(raw)), sha256(data).digest())
    return item, data


class Small(TestCase):
    def setUp(self):
        self.enterContext(patch.multiple(wire, HEIGHT=3, WIDTH=8, COUNT=24))
        self.enterContext(patch.multiple(mr, H=3, W=8))
        self.enterContext(patch.object(b.contract, "NATIVE", (3, 8)))

    def test_all_live_bits_invalid_and_full_byte(self):
        item, data = exposure(1)
        live, full = b.decode(item, data, True, perf_counter())
        self.assertEqual(live.conf[0].tolist(), [0, 16, 2, 18, 128, 144, 130, 146])
        self.assertEqual(full.conf[0, 7], 255)
        self.assertEqual(live.q[0, :2].tolist(), [0, 65535])
        self.assertEqual(live.invalid, 2)
        self.assertFalse(live.full or full.pixels.flags.writeable)
        self.assertEqual(b.contract.live_crc(full), live.crc)
        self.assertIsNone(b.decode(item, data, False, perf_counter())[1])
        with self.assertRaisesRegex(ValueError, "live_crc"):
            b.decode(b.replace(item, live_crc=1), data, False, perf_counter())
        with self.assertRaisesRegex(ValueError, "native_crc"):
            b.decode(item, data[::-1], True, perf_counter())

    def test_two_shards_and_global_crc_rejects(self):
        samples = [exposure(k) for k in range(1, 45)]

        def info(suite, seal, shard=None):
            start = 22*(shard or 0)
            chunk = samples if shard is None else samples[start:start+22]
            return dict(cam=CAM, source=seal, grid_sha=GRID, synthetic=True, physical=False,
                        blind=False, rtl_continuous=False, first_index=start, frame_count=len(chunk),
                        native_crc=tuple(item.native_crc for item, _ in chunk),
                        live_crc=tuple(item.live_crc for item, _ in chunk))

        def frames(suite, seal, shard):
            for i in range(22*shard, 22*shard+22):
                f = np.frombuffer(samples[i][1], wire.DTYPE).reshape(3, 8)
                yield i, f, CAM, "slot"

        self.enterContext(patch.object(b, "_initial", return_value=INITIAL))
        self.enterContext(patch.multiple(mr, info=info, frames=frames))
        args = ("movie_test", INITIAL, ["a"*64, "b"*64])
        bound = b.preflight(*args)
        self.assertEqual([x.seq for x in bound.exposures], list(range(1, 45)))
        self.assertFalse(bound.binding()["full_movie"])
        with self.assertRaisesRegex(ValueError, "partial_movie"):
            b.preflight(*args, ready="c"*64)
        with patch.object(mr, "COUNT", 44):
            full = b.preflight(*args, ready="c"*64)
            self.assertTrue(full.binding()["full_movie"])
        with self.assertRaisesRegex(ValueError, "wrong_initial"):
            b.preflight("movie_test", "0"*64, args[2])
        item, data = samples[22]
        altered = np.frombuffer(data, wire.DTYPE).copy()
        altered["raw_left"] = 1
        samples[22] = b.replace(item, native_crc=crc32(altered)), altered.tobytes()
        with self.assertRaisesRegex(ValueError, "replayed_eye"):
            b.preflight(*args)
        samples[22] = samples[0]
        with self.assertRaisesRegex(ValueError, "duplicate_or_bad_crc"):
            b.preflight(*args)

    def test_changed_bytes_after_preflight_stop_the_replay(self):
        item, data = exposure(1)
        prefix = b.Prefix("movie_test", INITIAL, ("a"*64,), None, CAM, GRID, (item,))
        with patch.object(mr, "root"), patch.object(mr, "location"), patch.object(mr, "path") as p:
            p.return_value.open.return_value = BytesIO(data[::-1])
            with self.assertRaisesRegex(ValueError, "changed_native_exposure"):
                list(b.stream(prefix))

    def exercise(self, count):
        # Tiny optical detector stub only. Keep the real Timeline, Session,
        # OHX1 admission, history ordering and stationary-window veto.
        sample = [exposure(k) for k in range(1, count+1)]
        prefix = b.Prefix("movie_test", INITIAL, ("a"*64,), None, CAM, GRID,
                          tuple(item for item, _ in sample))
        bridge = b.Bridge(prefix)
        engine = bridge.session
        def detector(frame, *, available):
            k = frame.seq
            self.assertFalse(frame.full)
            if k == 16:
                self.assertTrue(available)
                return Decision(k, "request", pulse=True, active=True)
            return Decision(k, "tracking", active=16 < k < 30)

        def feed(_):
            for item, data in sample:
                self.assertFalse(bridge.delivered)
                yield perf_counter(), item, data

        with patch.object(engine.timeline.selector, "observe", detector), \
                patch.object(engine.track, "push", return_value=None), \
                patch.object(b, "stream", feed), patch.object(b, "sleep", return_value=None):
            return bridge.replay()

    def test_last_live_motion_still_delivers_but_cannot_fit(self):
        report = self.exercise(110)
        self.assertEqual(report["delivered"], [
            dict(generation=1, issued=16, first=20, last_live=30, released=110)])
        self.assertFalse(report["hands_free"]["session"]["events"][0]["stationary"])
        self.assertEqual(report["audit"][0]["reason"], "moving_stop")
        self.assertEqual(report["permitted"], [])
        self.assertFalse(report["metric_authorized"])

    def test_stop_one_exposure_before_release_stays_incomplete(self):
        report = self.exercise(109)
        self.assertTrue(report["hands_free"]["session"]["events"][0]["incomplete"])
        self.assertEqual(report["delivered"], [])
        self.assertEqual(report["audit"], [])


class Clock(TestCase):
    def test_slow_decode_does_not_give_a_late_joint_extra_time(self):
        p = b.PERIOD
        t = [(0., p, p*1.5), (2*p, 3*p, 3.1*p), (3.5*p, 4.1*p, 4.4*p)]
        d = [(1, True, False, ""), (2, True, True, ""), (3, True, False, "")]
        result = b.playback_time(d, t, 5*p)
        self.assertEqual(result["permitted_by_deadline"], [1])
        self.assertEqual(result["missed_deadlines"], 2)
        self.assertEqual(result["joint_by_deadline"], [])
        self.assertAlmostEqual(result["interarrival_hz"], 2/(3.1*p))
        self.assertAlmostEqual(result["max_slip_ms"], 1100*p)
        self.assertEqual(d[1][2], True)  # original decision is unchanged

    def test_reversed_missing_and_single_frame(self):
        d = [(1, False, False, "")]
        self.assertIsNone(b.playback_time(d, [(1., 2., 3.)], 3.)["interarrival_hz"])
        with self.assertRaisesRegex(ValueError, "incomplete_clock"):
            b.playback_time(d, [], 4.)
        for t in [(1., 0., 2.), (0., 2., 1.), (1., 2., float("nan")), (1., 2., 5.)]:
            with self.assertRaisesRegex(ValueError, "nonmonotonic_clock"):
                b.playback_time(d, [t], 4.)


class AutoSmoke(TestCase):
    def test_actual_hd_empty_frame_no_command(self):
        data = bytes(wire.COUNT*wire.DTYPE.itemsize)
        pixels = np.frombuffer(data, wire.DTYPE).reshape(wire.HEIGHT, wire.WIDTH)
        item = b.Exposure(1, crc32(data), crc32(mr.codec.live(pixels)), sha256(data).digest())
        prefix = b.Prefix("movie_test", INITIAL, ("a"*64,), None, CAM, GRID, (item,))
        engine = b.Bridge(prefix)
        with patch.object(b, "stream", lambda _: iter([(perf_counter(), item, data)])):
            report = engine.replay()
        mr._separate()
        b.ledger.unchanged(b.versions())
        json.dumps(report, allow_nan=False)
        self.assertEqual(report["timeline"], [[1, "search_support", 0]])
        self.assertEqual(report["hands_free"]["session"]["events"], [])
        self.assertEqual(report["permitted"], [])


if __name__ == "__main__":
    run = main(exit=False)
    if sys.platform == "win32":
        print(memory_guard.peak())
    sys.exit(not run.result.wasSuccessful())
