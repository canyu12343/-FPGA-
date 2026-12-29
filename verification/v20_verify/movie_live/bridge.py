"""Diagnostic replay of consecutive public RTL movie shards into requested.Session.

No sockets, generated scene, controller commands, grading inputs or assumed
stop positions. The only trigger is the live selector's authorize callback.
"""
from argparse import ArgumentParser
from dataclasses import dataclass, replace
from hashlib import sha256
from pathlib import Path
import sys
from time import perf_counter, sleep
from zlib import crc32

HERE = Path(__file__).resolve().parent
VERIFY = HERE.parent
sys.path[:0] = [str(VERIFY/"in_motion"), str(VERIFY/"analytic_walk")]
import ledger
from ledger import mr, np, ensure
import walk
from geometry_v11.v20 import hd_probe, wire
from geometry_v11.v20.auto_pose.timeline import LAG, CLOSE
from geometry_v11.v20.requested import Session
from geometry_v11.v20.trackproof import contract

ensure(Path(ledger.__file__).resolve() == VERIFY/"in_motion/ledger.py" and
       Path(walk.__file__).resolve() == VERIFY/"analytic_walk/walk.py", "unexpected_driver")
ensure((LAG, CLOSE) == (4, 90), "changed_request_protocol")
PERIOD = contract.PERIOD / 27e6
REFERENCE = "reference_live_roundtrip_v1"
PACKED = "audited_native_projection_v1"
PIPELINE = "one_ahead_native_projection_v1"


@dataclass(frozen=True)
class Exposure:
    seq: int
    native_crc: int
    live_crc: int
    sha: bytes


@dataclass(frozen=True)
class Prefix:
    suite: str
    initial: str
    shards: tuple
    ready: str | None
    camera: dict
    grid_sha: str
    exposures: tuple

    def binding(self):
        return dict(suite=self.suite, initial=self.initial, shards=list(self.shards),
                    ready=self.ready, full_movie=self.ready is not None,
                    frame_count=len(self.exposures), grid_sha=self.grid_sha)


def _initial(suite):
    return mr.digest(mr.path(mr.root(suite), "start.json"))


def preflight(suite, initial, shards, ready=None):
    """Exhaust the public reader before timing. Never retain its image mappings."""
    ensure(0 < len(shards) <= len(mr.SHARDS) and len(set(shards)) == len(shards),
           "empty_or_repeated_shard")
    ensure(_initial(suite) == initial, "wrong_initial")
    exposures, eyes, live, native = [], set(), set(), set()
    for group, seal in enumerate(shards):
        meta = mr.info(suite, seal, shard=group)
        if not group:
            camera, grid = meta["cam"], meta["grid_sha"]
        start = len(exposures)
        expected = min(2*mr.N, mr.COUNT-start)
        ensure(meta["first_index"] == start and meta["frame_count"] == expected
               and meta["cam"] == camera and meta["grid_sha"] == grid
               and meta["source"] == seal and meta["synthetic"] is True
               and not (meta["physical"] or meta["blind"] or meta["rtl_continuous"]),
               "wrong_scope")
        for i, f, cam, _ in mr.frames(suite, seal, shard=group):
            j = i-start
            ensure(i == len(exposures) and 0 <= j < expected and cam == camera
                   and f.dtype == wire.DTYPE and f.shape == (mr.H, mr.W)
                   and f.flags.c_contiguous and not f.flags.writeable, "bad_exposure")
            a, b = meta["native_crc"][j], meta["live_crc"][j]
            ensure(a == crc32(f) and a not in native and b not in live, "duplicate_or_bad_crc")
            native.add(a)
            live.add(b)
            for key in ("raw_left", "raw_right"):
                identity = sha256(f[key].tobytes()).digest()
                ensure(identity not in eyes, "replayed_eye")
                eyes.add(identity)
            exposures.append(Exposure(i+1, a, b, sha256(f).digest()))
            del f
        ensure(len(exposures) == start+expected, "truncated_shard")
    if ready is not None:
        ensure(len(exposures) == mr.COUNT, "partial_movie")
        full = mr.info(suite, ready)
        ensure(full["frame_count"] == mr.COUNT and full["first_index"] == 0
               and full["cam"] == camera and full["grid_sha"] == grid
               and full["source"] == ready
               and full["native_crc"] == tuple(x.native_crc for x in exposures)
               and full["live_crc"] == tuple(x.live_crc for x in exposures), "wrong_ready")
    ensure(_initial(suite) == initial, "source_changed")
    return Prefix(suite, initial, tuple(shards), ready, camera, grid, tuple(exposures))


def stream(prefix):
    """One immutable frame at a time, rechecking the exact preflight bytes.

    Repeating a slot's full audit in the middle of a stop would incorrectly
    charge its eleven frame checks against a single LIVE delivery budget.
    """
    folder = mr.root(prefix.suite)
    size = wire.COUNT*wire.DTYPE.itemsize
    for offset in range(0, len(prefix.exposures), mr.N):
        slot = mr.location(folder, offset//mr.N)
        with mr.path(slot, "stream.bin").open("rb") as src:
            for item in prefix.exposures[offset:offset+mr.N]:
                start = perf_counter()
                data = src.read(size)
                ensure(len(data) == size and sha256(data).digest() == item.sha,
                       "changed_native_exposure")
                yield start, item, data
            ensure(not src.read(1), "extra_native_exposure")


def decode(item, data, history, start):
    """Use the real three-bit LIVE flags and full seven-byte STILL layout."""
    ensure(crc32(data) == item.native_crc, "native_crc")
    native = np.frombuffer(data, wire.DTYPE).reshape(wire.HEIGHT, wire.WIDTH)
    payload = mr.codec.live(native)
    ensure(crc32(payload) == item.live_crc, "live_crc")
    q, flags, trusted, preview, _ = wire.unpack(payload, False)
    ensure(np.array_equal(q, native["disp_q"]) and
           np.array_equal(flags, native["conf"] & wire.CONF_LIVE) and
           np.array_equal(preview, (native["left"] >> 4)*17), "live_roundtrip")
    return frames(item, data, history, start, q, flags, trusted, preview)


def frames(item, data, history, start, q, flags, trusted, preview):
    """Both decoders enter the same clock, counts and requested STILL path."""
    invalid = wire.COUNT-int(np.count_nonzero((q > 0) & (q < 6144)))
    excluded = wire.COUNT-int(np.count_nonzero(trusted))
    # This is a virtual MODE2 descriptor, not a measured DVP clock.
    live = wire.Frame(walk.PROFILE, item.seq, round(item.seq*contract.PERIOD),
                      0, 865, 865, item.live_crc, invalid, excluded, 647333,
                      start, perf_counter(), 0, q, flags, trusted, preview, None)
    return live, still(live, item, data) if history else None


def still(live, item, data):
    """Decode a requested exposure from the same immutable bytes as its LIVE."""
    ensure(item.seq == live.seq and item.live_crc == live.crc, "wrong_history_source")
    q, flags, trusted, left, pixels = wire.unpack(data, True)
    return replace(live, crc=item.native_crc, q=q, conf=flags, trusted=trusted,
                   preview=left, pixels=pixels)


def playback_time(decisions, times, stop, *, first_due=None):
    """Wall time in this diagnostic process. Never a sensor or display rate."""
    ensure(len(times) == len(decisions) > 0, "incomplete_clock")
    ticks = np.asarray(times, dtype=float)
    ensure(ticks.shape == (len(decisions), 3) and np.isfinite(ticks).all()
           and np.isfinite(stop) and stop >= ticks[-1, -1], "nonmonotonic_clock")
    begin, arrival, decided = ticks.T
    if first_due is None:
        ensure((np.diff(ticks.ravel()) >= 0.).all(), "nonmonotonic_clock")
        deadline = arrival[0] + np.arange(1, len(times)+1)*PERIOD
    else:
        # Only the next read may overlap a decision. The source does not
        # amend its deadlines when a read or the consumer falls behind.
        due = first_due + np.arange(len(times))*PERIOD
        ensure(np.isfinite(first_due) and (begin <= arrival).all() and (arrival >= due).all()
               and (arrival <= decided).all() and (np.diff(arrival) > 0.).all()
               and (arrival[:-1] <= begin[1:]).all() and (np.diff(decided) >= 0.).all(),
               "nonmonotonic_clock")
        deadline = due + PERIOD
    gap = np.diff(arrival)
    lag = (arrival - (deadline - PERIOD))*1000.
    late = decided > deadline
    def stats(values):
        return np.percentile(values, [50, 95, 100]).tolist() if len(values) else None
    def in_time(j):
        return [row[0] for row, over in zip(decisions, late, strict=True)
                if row[j] and not over]
    return dict(scope="one_process_memory_diagnostic", physical=False, total_s=stop-begin[0],
                interarrival_hz=len(gap)/float(gap.sum()) if gap.sum() > 0 else None,
                spacing_ms_p50_p95_max=stats(gap*1000.),
                preparation_ms_p50_p95_max=stats((arrival-begin)*1000.),
                decision_ms_p50_p95_max=stats((decided-arrival)*1000.),
                max_slip_ms=max(0., float(lag.max())),
                missed_deadlines=int(late.sum()),
                permitted_by_deadline=in_time(1), joint_by_deadline=in_time(2),
                arrival_ms=((arrival-arrival[0])*1000.).tolist(),
                decided_ms=((decided-arrival[0])*1000.).tolist())


class Bridge:
    """One session across all shard boundaries. No manual request interface."""
    def __init__(self, prefix, decoder=decode, *, pipeline=None):
        self.prefix = prefix
        self.decoder = decoder
        self.pipeline = pipeline
        self.history = walk.History(offload=pipeline is not None)
        self.session = Session(walk.PROFILE, dict(prefix.camera),
                               source=contract.digest(prefix.binding()), grid_sha=prefix.grid_sha,
                               mode="extent", confirmed=True, same_support=True, fixed=False,
                               native_crc={}, live_crc={}, authorize=self.history.authorize)
        self.decisions, self.delivered, self.samples = [], [], []
        self.last = None
        self.times = []

    def push(self, start, item, data):
        seq = item.seq
        ensure(seq == len(self.decisions)+1, "live_gap")
        offset = self.history.offset(seq)
        live, full = self.decoder(item, data, 0 <= offset < 8, start)
        if self.last is not None:
            delay = self.last+PERIOD-perf_counter()
            if delay > 0:
                sleep(delay)
        self.last = perf_counter()
        live = replace(live, complete_s=self.last)
        self.observe(start, offset, live, full)

    def observe(self, start, offset, live, full):
        """The session thread alone can stage, decide, release and report."""
        seq = live.seq
        tx, engine = self.history, self.session
        arm = tx.stage(engine, live, full)
        ok, joint, prior, reason = engine.live(live, arm)
        ensure(not engine.failure, engine.failure)
        permitted = engine.publishable(ok, prior)
        current = engine.log[-1][2]
        ensure(not permitted or (current and current == engine.audit[-1]["visit"]),
               "retired_overlay")
        self.times.append((start, live.complete_s, perf_counter()))
        self.decisions.append((seq, permitted, bool(permitted and joint), reason))
        if permitted and (not self.samples or self.samples[-1]["visit"] != current):
            # Historical diagnostic only. Never publish a number just because
            # a worker finished, or carry a number into an unpermitted frame.
            shape = hd_probe.geometry(engine.screen.geometry, self.prefix.camera)
            self.samples.append(dict(seq=seq, visit=current, joint=bool(joint),
                                     dims_mm=shape["dims"], volume_cm3=shape["volume_cm3"],
                                     rig_range_mm=shape["rig_range_mm"]))
        if offset == CLOSE:
            generation, issued = tx.commands[-1]
            ensure(seq == issued+LAG+CLOSE and len(tx.frames) == 8, "early_history")
            tx.release(engine)
            ensure(not engine.failure, engine.failure)
            self.delivered.append(dict(generation=generation, issued=issued, first=issued+LAG,
                                       last_live=issued+LAG+10, released=seq))

    def replay(self):
        engine, prefix = self.session, self.prefix
        try:
            if self.pipeline is not None:
                self.pipeline.drive(self)
            else:
                for start, item, data in stream(prefix):
                    self.push(start, item, data)
                    del data
            ensure(len(self.decisions) == len(prefix.exposures) > 0, "incomplete_replay")
            stop = perf_counter()
        except BaseException:
            engine.cut("invalid_movie_replay")
            raise
        finally:
            self.history.close()
            engine.close()
        ensure(not engine.failure, engine.failure)
        evidence = {"source": {"stop": stop}}
        engine.append_evidence(evidence, {})
        info = evidence["hands_free"]
        events = info["session"]["events"]
        ensure([(e["generation"], e["issued"]) for e in events] == self.history.commands
               and [e["seal"] for e in events if not e["incomplete"]] ==
               [e["released"] for e in self.delivered], "different_history")
        allowed = [seq for seq, ok, _, _ in self.decisions if ok]
        joined = [seq for seq, _, joint, _ in self.decisions if joint]
        ensure(joined == [p[0] for p in engine.track.permits], "unwitnessed_joint")
        report = engine.report or {}
        ensure(not info["authorized"] and not report.get("metric_authorized"), "authorization")
        due = None if self.pipeline is None else self.pipeline.first_due
        playback = playback_time(self.decisions, self.times, stop, first_due=due)
        if self.pipeline is not None:
            playback["pipeline"] = self.pipeline.report(self.times)
        return dict(binding=prefix.binding(), synthetic=True, diagnostic_only=True, physical=False,
                    rtl_continuous=False, metric_authorized=False, accuracy_verified=False,
                    blind=False, identity_verified=False, transport="memory", nominal_hz=1./PERIOD,
                    playback=playback,
                    first_permitted_samples=self.samples,
                    decisions=self.decisions, delivered=self.delivered, audit=engine.audit,
                    timeline=[list(row[:3]) for row in engine.log], hands_free=info,
                    permitted=allowed, joint_permitted=joined, retired=engine.retired,
                    joint_reason=report.get("reason"), joint_accepted=report.get("accepted"))


def versions(packed=False, pipeline=False):
    extra = [HERE/"packed_replay.py"] if packed or pipeline else []
    if pipeline:
        extra.append(HERE/"pipeline.py")
    return ledger.versions(Path(__file__), Path(walk.__file__), Path(mr.codec.__file__),
                           VERIFY/"analytic_walk/motion_rig.py", VERIFY/"turn_witness/laboratory.py",
                           *extra)


def _previous(previous, suite, initial, shards, mode, files):
    """Reject incompatible receipts before opening the movie or starting a session."""
    ensure(len(previous) == 2, "bad_previous")
    prior = ledger.frozen(ledger.path(ledger.output(previous[0]), "live.json"), previous[1])
    ensure(type(prior) is dict and prior.get("decoder") == mode, "previous_decoder")
    old_files = prior.get("versions")
    accelerator = (HERE/"packed_replay.py").relative_to(ledger.ROOT).as_posix()
    producer = (HERE/"pipeline.py").relative_to(ledger.ROOT).as_posix()
    # Include every current dependency. Extra modules loaded lazily by a
    # previous session must still exist with precisely the recorded bytes.
    ensure(type(old_files) is dict and (accelerator in old_files) == (mode != REFERENCE)
           and (producer in old_files) == (mode == PIPELINE)
           and all(old_files.get(key) == value for key, value in files.items()),
           "previous_versions")
    ledger.unchanged(old_files)
    old = prior.get("binding")
    ensure(type(old) is dict and old.get("suite") == suite and old.get("initial") == initial
           and type(old.get("shards")) is list and 0 < len(old["shards"]) < len(shards)
           and tuple(old["shards"]) == shards[:len(old["shards"])]
           and old.get("frame_count") == len(old["shards"])*2*mr.N
           and old.get("full_movie") is False and old.get("ready") is None, "unrelated_prefix")
    ensure(type(prior.get("timeline")) is list and
           len(prior["timeline"]) == old["frame_count"], "incomplete_previous_timeline")
    return prior


def _packed_decoder(prefix):
    if __package__:
        from . import packed_replay
    else:
        import packed_replay
    ensure(Path(packed_replay.__file__).resolve() == HERE/"packed_replay.py",
           "unexpected_packed_decoder")
    # The script entry is __main__. Pass its existing objects explicitly.
    return packed_replay.Decoder(sys.modules[__name__], prefix)


def _pipeline():
    if __package__:
        from . import pipeline
    else:
        import pipeline
    ensure(Path(pipeline.__file__).resolve() == HERE/"pipeline.py", "unexpected_producer")
    return pipeline.Pipeline(sys.modules[__name__])


def replay(suite, initial, shards, ready=None, previous=None, *, packed=False, pipeline=False):
    """Shared read-only driver. Only run() below creates an output receipt."""
    ensure(type(packed) is bool and type(pipeline) is bool and not (packed and pipeline),
           "invalid_decoder_mode")
    shards = tuple(shards)
    mode = PIPELINE if pipeline else PACKED if packed else REFERENCE
    files = versions(packed, pipeline)
    prior = (_previous(previous, suite, initial, shards, mode, files)
             if previous is not None else None)
    prefix = preflight(suite, initial, shards, ready)
    if prior:
        ensure(prior["binding"].get("grid_sha") == prefix.grid_sha and
               len(prior["timeline"]) < len(prefix.exposures), "unrelated_prefix")
    decoder = _packed_decoder(prefix) if packed or pipeline else decode
    result = Bridge(prefix, decoder=decoder, pipeline=_pipeline() if pipeline else None).replay()
    if packed or pipeline:
        result.update(decoder.summary())
    if prior:
        ensure(prior["timeline"] == result["timeline"][:len(prior["timeline"])],
               "retrospective_selection")
    ensure(_initial(suite) == initial, "source_changed")
    folder = mr.root(suite)
    for group, seal in enumerate(shards):
        ensure(mr.digest(mr.scope(folder, group)[0]) == seal, "shard_changed")
    if ready is not None:
        ensure(mr.digest(mr.scope(folder, None)[0]) == ready, "ready_changed")
    ledger.unchanged(files)
    result.update(versions=versions(packed, pipeline), decoder=mode, previous=previous)
    return result


def run(suite, initial, name, shards, ready=None, previous=None, *, packed=False, pipeline=False):
    result = replay(suite, initial, shards, ready, previous, packed=packed, pipeline=pipeline)
    seal = ledger.save(ledger.output(name, create=True), "live.json", result)
    print("FULL" if ready else "PREFIX", result["binding"]["frame_count"],
          "releases", len(result["delivered"]),
          "permitted", len(result["permitted"]), "joint", len(result["joint_permitted"]))
    print("LIVE", name, seal)


def main(argv=None):
    parser = ArgumentParser(description=__doc__)
    for key in ("suite", "initial", "name"):
        parser.add_argument(key)
    parser.add_argument("shards", nargs="+")
    parser.add_argument("--ready", help="optional full 605-exposure READY SHA-256")
    parser.add_argument("--previous", nargs=2, metavar=("NAME", "SHA256"))
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--packed", action="store_true",
                       help="audit LIVE round trips up front, then project each SHA-checked frame")
    modes.add_argument("--pipeline", action="store_true",
                       help="audited projection with a one-frame producer and absolute clock")
    run(**vars(parser.parse_args(argv)))


if __name__ == "__main__":
    main()
