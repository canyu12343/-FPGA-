"""Overlap per-frame tracking and selection without changing the stop protocol.

Preflight verifies the byte-for-byte public projection on every exposure.
No preflight image or result is provided to a running worker. Keep an upper
bound of one future read and the original post-trigger history timing.
"""

from argparse import ArgumentParser
from pathlib import Path
import sys
from time import perf_counter
from zlib import crc32

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent / "roof_edges"), str(HERE.parent / "early_review")]
import accelerated as a
from accelerated import (
    bridge,
    reader,
    seq,
    trial,
    timed,
    ensure,
    mr,
    digest,
    save,
    output,
    unchanged,
)
from geometry_v11.v20 import slot_project, quick_admit
import completions

prepare = quick_admit.bind(timed.Joined)


class Projector:
    """No raw sensor fields, image cache or separately selected timestamps."""

    def __init__(self, prefix):
        start = perf_counter()
        rows = []
        for at, item, data in bridge.stream(prefix):
            ensure(
                item is prefix.exposures[len(rows)] and item.seq == len(rows) + 1,
                "preflight_sequence",
            )
            live, _ = bridge.decode(item, data, False, at)
            q, confidence, keep, view, bad, excluded = slot_project.convert(data)
            for array, ref in zip(
                (q, confidence, keep, view),
                (live.q, live.conf, live.trusted, live.preview),
            ):
                ensure(
                    not array.flags.writeable
                    and array.flags.c_contiguous
                    and array.dtype == ref.dtype
                    and mr.np.array_equal(array, ref),
                    "not_equivalent",
                )
            ensure(bad == live.invalid and excluded == live.excluded, "changed_counts")
            rows.append(item)
            del array, ref, live, data, q, confidence, keep, view
        ensure(len(rows) == len(prefix.exposures) > 0, "missing_exposure")
        self.rows = tuple(rows)
        self.idx = 0
        self.seconds = perf_counter() - start

    def __call__(self, item, data, history, start):
        ensure(
            self.idx < len(self.rows)
            and item is self.rows[self.idx]
            and item.seq == self.idx + 1
            and crc32(data) == item.native_crc,
            "live_integrity",
        )
        q, c, m, preview, bad, excluded = slot_project.convert(data)
        # Same virtual descriptor as movie_live.bridge.frames(). No history
        # substitution, and both count fields have been checked in preflight.
        f = bridge.wire.Frame(
            bridge.walk.PROFILE,
            item.seq,
            round(item.seq * bridge.contract.PERIOD),
            0,
            865,
            865,
            item.live_crc,
            bad,
            excluded,
            647333,
            start,
            perf_counter(),
            0,
            q,
            c,
            m,
            preview,
            None,
        )
        self.idx += 1
        return f, bridge.still(f, item, data) if history else None

    def summary(self):
        ensure(self.idx == len(self.rows), "incomplete_exposures")
        return dict(reference_roundtrips=self.idx, reference_roundtrip_s=self.seconds)


class Tracker:
    """Move one call forward within a tick; never add a second job or worker."""

    def __init__(self, inner):
        self.inner = inner
        self.pending = None
        self.count = 0
        self.fences = []

    def __getattr__(self, name):
        return getattr(self.inner, name)

    @property
    def failure(self):
        return self.inner.failure

    @failure.setter
    def failure(self, v):
        self.inner.failure = v

    def begin(self, f, requests):
        ensure(self.pending is None, "unacknowledged_tracking")
        # The existing controller seals an interval on the 11th image.
        # It carries all three intervals on the third seal only.
        if requests and f.seq == requests[-1].first + 10:
            self.fences.append(f.seq)
            return
        # After the last fence Session already overlaps the two tasks.
        if len(requests) == 3 and f.seq > requests[-1].first + 10:
            return
        self.inner.push(f, None)
        self.pending = f
        self.count += 1

    def push(self, f, spans):
        if self.pending is not None:
            ensure(self.pending is f and spans is None, "tracking_collision")
            self.pending = None
        else:
            self.inner.push(f, spans)

    def finish_frame(self):
        ensure(self.pending is None, "missing_tracking_call")


class Stamps(list):
    """Capture the actual result collection point, including after the last LIVE."""

    def __init__(self):
        super().__init__()
        self.latest = None
        self.history = []

    def append(self, row):
        self.history.append([row["visit"], self.latest, perf_counter()])
        super().append(row)


class Engine(a.Engine):
    ordered = True

    def prepare(self, first, cam):
        note = {"fallback": False}
        tic = perf_counter()
        view = prepare(first, cam, note, checkpoint=self.check)
        elapsed = (perf_counter() - tic) * 1000
        self.log.append(
            dict(
                method=note.get("method", "none"),
                ordinary=view.ordinary,
                reason=view.reason,
                ms=round(elapsed, 3),
                rim=note.get("drift"),
                roof=note.get("roof", {}).get("drift"),
            )
        )
        if not view.ordinary:
            prior, _, _ = trial.acquire(first, cam, primary=True)
            ensure(prior.signatures == view.signatures, "changed_baseline")
            self.log[-1].update(fallback=prior.reason)
            return prior
        return view


class Scheduled(Engine):
    """Isolated diagnostic only. No change to the reference fitter."""

    def freeze(self, visits, *, confirmed, same_support):
        from geometry_v11.v20.geometry_lane import fit

        plan = fit.freeze(visits, confirmed=confirmed, same_support=same_support,
                          stats=self.fit_log, checkpoint=self.check)
        self.freeze_sha = plan.digest
        return plan


class Flow(a.Flow):
    def __init__(self, prefix, *, channel=None):
        super().__init__(
            prefix,
            packed=True,
            decoder=Projector(prefix) if channel is None else channel,
            engine=Engine(),
        )
        s = self.session
        ensure(not s.audit and not s.track.queue and not s.log, "already_used")
        self.clock = Stamps()
        s.audit = self.clock
        self.lane = Tracker(s.track)
        s.track = self.lane
        s.rebin = True
        self.times_wire = []

    def attach_lane(self, prefix, cleanup, foreground, *, cores=None):
        from geometry_v11.v20.geometry_lane import GeometryLane
        import psutil

        s = self.session
        ensure(s.actor is self.book and not self.session.log and not s.audit,
               "lane_joined_late")
        binding = dict(profile=bridge.walk.PROFILE, cam=dict(prefix.camera),
                       source=bridge.contract.digest(prefix.binding()), grid_sha=prefix.grid_sha)
        proxy = GeometryLane(Scheduled, self.engine, binding, foreground=foreground,
                             cores=psutil.Process().cpu_affinity() if cores is None else cores)
        cleanup.callback(proxy.close)
        self.book.cut("replaced_before_start")
        self.book = s.actor = proxy
        return proxy

    def observe(self, start, offset, live, full):
        self.clock.latest = live.seq
        self.times_wire.append((live.first_s, live.complete_s))
        begun = perf_counter()
        try:
            self.lane.begin(live, self.session.timeline.entries)
            super().observe(start, offset, live, full)
            self.lane.finish_frame()
        except Exception:
            print(
                "WITHDRAW",
                live.seq,
                dict(
                    arrival_ms=round(1000 * (live.complete_s - live.first_s), 2),
                    wait_ms=round(1000 * (begun - live.complete_s), 2),
                    controller_ms=round(1000 * (perf_counter() - begun), 2),
                    motion=self.lane.failure,
                    phase=offset,
                    received=len(self.lane.finished),
                ),
                flush=True,
            )
            raise
        finally:
            self.clock.latest = None

    def replay(self):
        doc = super().replay()
        events = doc["hands_free"]["session"]["events"]
        gaps = [
            (round((b - a) * 1000.0, 2), i + 1)
            for i, (a, b) in enumerate(self.times_wire)
        ]
        gap_pair = [
            (round((b[1] - a[1]) * 1000.0, 2), i + 2)
            for i, (a, b) in enumerate(zip(self.times_wire, self.times_wire[1:]))
        ]
        print(
            "MOTION",
            dict(
                error=self.lane.failure,
                done=len(self.lane.finished),
                queued=self.lane.max_pending,
                burst_ms_frame=max(gaps),
                arrival_gap_ms_frame=max(gap_pair),
                fences=self.lane.fences,
                expected=[event["last"] for event in events],
                late_posts=len(doc["journal"]["late_posts"]),
                collected=self.clock.history,
            ),
            flush=True,
        )
        ensure(
            not self.lane.failure
            and self.lane.fences == [event["last"] for event in events],
            "incomplete_motion",
        )
        ensure(
            [item[0] for item in self.clock.history]
            == [r["generation"] for r in events],
            "lost_harvest",
        )
        doc["audit"] = list(self.clock)
        j = doc["journal"]
        j.update(
            early_push_count=self.lane.count,
            fences=self.lane.fences,
            collection_s=self.clock.history,
            wire_s=self.times_wire,
        )
        if doc.get("review"):
            proof = doc["review"]["evidence"]
            ensure(
                proof["ordered_seed_rows"] and proof["batched_difference"],
                "incorrect_evidence",
            )
        return doc


def run(initial, ready, name, prediction, seal, compact=False, foreground=False, isolate=False,
        split_cores=False, vector_live=False):
    ensure(sys.dont_write_bytecode and "movie_stage" not in sys.modules, "isolation")
    ensure(not split_cores or isolate, "split_cores_requires_isolate")
    ensure(not vector_live or compact, "live8_requires_compact_source")
    import cv2, gc, psutil

    split = None
    if split_cores:
        import core_split
        split_source = HERE / "core_split.py"
        ensure(Path(core_split.__file__) == split_source, "wrong_split_module")
        split = core_split.Binding(psutil.Process(), core_split.partition(*core_split.topology()),
                                   foreground)

    cv2.setNumThreads(1)
    cv2.ocl.setUseOpenCL(False)
    seq.room()
    suite = "movie_a"
    slot_digest = slot_project.check()
    slot_project.connect()
    reader.connect()
    library = digest(reader.names()[0])
    folder = mr.root(suite)
    if isolate:
        # Import all kernels before capturing file identities. The child
        # receives only factory, binding and the released observation group.
        from geometry_v11.v20.geometry_lane import fit
        from geometry_v11.v20 import fast_seal

        ensure(compact and fit and fast_seal, "isolation_requires_compact_source")
    shards = tuple(digest(mr.scope(folder, i)[0]) for i in range(len(mr.SHARDS)))
    files = dict(bridge.versions(False, True), **trial.versions())
    files.update(
        bridge.ledger.versions(
            Path(__file__),
            Path(timed.__file__),
            Path(a.__file__),
            reader.SOURCE,
            slot_project.SOURCE,
            Path(completions.__file__),
        )
    )
    if split:
        files.update(bridge.ledger.versions(split_source))
        split.audit["module_sha256"] = files[split_source.relative_to(bridge.ledger.ROOT).as_posix()]
    if vector_live:
        from geometry_v11.v20 import live_decode
        files.update(bridge.ledger.versions(Path(live_decode.__file__), live_decode.SRC))
        vector_id = live_decode.identity()
        live_decode.connect()
    prefix = bridge.preflight(suite, initial, shards, ready)
    from contextlib import ExitStack

    with ExitStack() as cleanup:
        if compact:
            import compact_channel as channel
            import tempfile

            files.update(
                bridge.ledger.versions(Path(channel.__file__), channel.native.SRC)
            )
            native_digest = digest(channel.native.names()[0])
            scratch = cleanup.enter_context(
                tempfile.TemporaryFile(
                    mode="w+b", dir=channel.path_for_spool(), buffering=0
                )
            )
            transport = channel.Channel(prefix, scratch, vector_live=vector_live)
            driver = transport.attach(Flow(prefix, channel=transport))
        else:
            driver = Flow(prefix)
        if isolate:
            # ExitStack closes the lane first, then restores the parent on
            # every exit, including an exception during binding or replay.
            if split:
                cleanup.callback(split.restore)
            proxy = driver.attach_lane(prefix, cleanup, foreground,
                                       cores=split.spawn_cpus() if split else None)
            if split:
                split.bind(psutil.Process(proxy.child.pid), proxy.ready)
        # Release preflight allocations and avoid oversubscription by OpenCV.
        # Only the private replay may use normal desktop priority, never high.
        gc.collect()
        wait = perf_counter()
        if isolate:
            from time import sleep

            # Warm-up, interpreter start and file cache spikes are outside
            # timed acquisition. Never suspend the session once begun.
            while (psutil.virtual_memory().available < 2620 * 2**20
                   and perf_counter() - wait < 150):
                sleep(2.)
            seq.room()
        worker = psutil.Process()
        prior = worker.nice()
        if split:
            ensure(int(prior) == split.prior, "changed_split_priority")
        old = sys.getswitchinterval()
        state = dict(
            core_ids=worker.cpu_affinity(),
            opencv_threads=cv2.getNumThreads(),
            foreground=foreground,
            isolated=isolate,
            capacity_wait_s=round(perf_counter() - wait, 3),
            free_mib=int(psutil.virtual_memory().available / 2**20),
        )
        print("READY", state, flush=True)
        try:
            if foreground:
                worker.nice(psutil.NORMAL_PRIORITY_CLASS)
            state["priority"] = int(worker.nice())
            if split:
                split.audit["before"] = split.verify()
                state["split_cores"] = split.audit
            # Local to this process. Restrict long interpreter holds during fitting.
            sys.setswitchinterval(0.001)
            result = driver.replay()
            if split:
                split.audit["after"] = split.verify()
        finally:
            sys.setswitchinterval(old)
            if foreground:
                worker.nice(prior)
        result["host"] = state
        if isolate:
            book = result["journal"]["book"]
            ensure(book["reviewer"] == "fast_seal" and "process" in book
                   and book["process"]["peaks_sum_includes_shared_twice_mib"] < 680,
                   "lost_or_large_worker")
            if split:
                ensure(book["process"]["begin"] == proxy.ready, "changed_geometry_binding")
        result.update(driver.decoder.summary())
        if compact:
            expected = vector_id[1] if vector_live else native_digest
            ensure(result["compact"]["receiver"] == expected
                   and digest(channel.native.names()[0]) == native_digest,
                   "changed_OSH4_receiver")
            for field in result["compact"]["still"]:
                number, offset, start, end = field
                limit = number + bridge.CLOSE - offset
                ensure(
                    driver.pipeline.rows[number - 1].taken <= start <= end
                    and end <= driver.pipeline.rows[limit - 1].posted,
                    "early_or_late_read",
                )
    if split:
        ensure(split.audit.get("restored") == split.audit["initial"], "split_not_restored")
    result["window"] = timed.window(result)
    result["posted"] = a.posted(result)
    result["acceleration"] = dict(
        prebuilt_read7=library,
        live_projection=slot_digest,
        identity_parallel=True,
        review_once=not isolate,
        fast_seal=isolate,
        fast_freeze=isolate,
        batched=True,
        early_push=True,
        ordered_foreground=True,
        interpreter_ms=1.0,
    )
    if vector_live:
        ensure(live_decode.identity() == vector_id, "changed_live8_identity")
        result["acceleration"].update(live8=vector_id[1], scalar_osh4=native_digest)
    result["comparison"] = a.compare(result, prediction, seal)
    ensure(result["comparison"]["identical"], "nonidentical_plan_or_review")
    elapsed = completions.audit(result)
    result["receipts"] = elapsed
    print(
        "COMPLETE",
        elapsed["complete"]["on_time"],
        elapsed["complete"]["on_time_hz"],
        "worst",
        elapsed["complete"]["worst_10s"],
        "LINKED",
        elapsed["linked"]["first"],
        elapsed["linked"]["count"],
        flush=True,
    )
    ensure(
        bridge._initial(suite) == initial
        and digest(mr.scope(folder, None)[0]) == ready,
        "changed_origin",
    )
    ensure(
        all(digest(mr.scope(folder, i)[0]) == h for i, h in enumerate(shards)),
        "changed_shards",
    )
    ensure(
        digest(reader.names()[0]) == library and slot_project.check() == slot_digest,
        "changed_code",
    )
    ensure("movie_stage" not in sys.modules, "unexpected_grading")
    unchanged(files)
    result.update(
        versions=files,
        decoder="compact_live_still_by_request" if compact else bridge.PIPELINE,
        experiment=("isolated_geometry" if isolate else
                    "compact_overlap" if compact else "bounded_overlap"),
        peak_mib=a.room(),
    )
    receipt = save(output(name, create=True), "live.json", result)
    print("LIVE", name, receipt)


if __name__ == "__main__":
    parser = ArgumentParser()
    parser.add_argument("--isolate", action="store_true")
    parser.add_argument("--split-cores", action="store_true",
                        help="Reserve two separate physical cores for --isolate (Win64)")
    parser.add_argument("--compact", action="store_true")
    parser.add_argument("--vector-live", action="store_true",
                        help="Decode only compact LIVE with the prebuilt SSSE3 library")
    parser.add_argument(
        "--foreground",
        action="store_true",
        help="Normal priority for the replay process during the timed segment only",
    )
    for key in ("initial", "ready", "name", "prediction", "seal"):
        parser.add_argument(key)
    args = parser.parse_args()
    if args.split_cores and not args.isolate:
        parser.error("--split-cores requires --isolate")
    if args.vector_live and not args.compact:
        parser.error("--vector-live requires --compact")
    run(**vars(args))
