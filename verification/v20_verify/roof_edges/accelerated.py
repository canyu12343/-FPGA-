"""One-slot, wall-clock 720p replay with no relaxed measurement gate.

Source, start, review and selector are identical to the untuned driver. Only
the preparation schedule, repeated verification and solve schedule change.
The measured end time includes handoff and retirement, not just the controller.
"""

from argparse import ArgumentParser
from pathlib import Path
import sys
import gc
from time import perf_counter, sleep

import timed
from timed import (
    bridge,
    seq,
    trial,
    mr,
    ensure,
    frozen,
    path,
    output,
    digest,
    save,
    unchanged,
)
from geometry_v11.v20 import early_solver, hd
from geometry_v11.v20.early_review import EarlyBook
from geometry_v11.v20.trackproof import packed as reader


class Engine(timed.Engine):
    batched = True

    def __init__(self):
        super().__init__()
        self.fit_log = {}
        self.check = None

    def prepare(self, first, cam):
        view = super().prepare(first, cam)
        if not view.ordinary:
            # Never turn a failed supplemental search into a new partial.
            # The original independent branch owns partial observations.
            prior, _, _ = trial.acquire(first, cam, primary=True)
            ensure(prior.signatures == view.signatures, "changed_baseline")
            self.log[-1].update(fallback=prior.reason)
            return prior
        return view

    def freeze(self, visits, *, confirmed, same_support):
        plan = early_solver.freeze(
            visits,
            confirmed=confirmed,
            same_support=same_support,
            stats=self.fit_log,
            checkpoint=self.check,
        )
        self.freeze_sha = plan.digest
        return plan


class Flow(timed.Timed):
    def __init__(self, prefix, *, packed, decoder=None, engine=None):
        super().__init__(prefix, decoder=decoder)
        self.engine = engine if engine is not None else Engine()
        s = self.session
        self.book = EarlyBook(
            bridge.walk.PROFILE,
            dict(prefix.camera),
            source=bridge.contract.digest(prefix.binding()),
            grid_sha=prefix.grid_sha,
            engine=self.engine,
            packed=packed,
            parallel_identity=True,
        )
        self.engine.check = self.book._checkpoint
        s.actor = self.book
        s.fast_still = True
        s.packed = packed
        s.rebin = False
        self.harvest = []
        self.release = []

    def observe(self, start, offset, live, full):
        count = len(self.session.audit)
        super().observe(start, offset, live, full)
        now = perf_counter()
        if len(self.session.audit) > count:
            self.harvest.append((self.session.audit[-1]["visit"], live.seq, now))
        if offset == bridge.CLOSE:
            self.release.append((live.seq, now))

    def replay(self):
        try:
            result = super().replay()
            rows = self.pipeline.rows
            session = self.session
            audit = self.book.timings()
            timed_out = [r.seq for r in rows if r.posted > r.due + bridge.PERIOD]
            playback = result["playback"]
            ensure(
                set(playback["pipeline"]["missed_decisions"]) <= set(timed_out),
                "invalid_handoff_clock",
            )
            journal = dict(
                entered_s=self.pipeline.first_due,
                posted_s=[r.posted for r in rows],
                decisions_s=[r[2] for r in self.times],
                released_s=self.release,
                harvested_s=self.harvest,
                book=audit,
                freeze=self.engine.fit_log,
                track_done=session.track.finished,
                permits=session.track.permits,
                observer_ms=[x[3] for x in session.log],
            )
            journal["late_posts"] = timed_out
            journal["shape_tickets"] = [
                i for i in result["permitted"] if i not in timed_out
            ]
            journal["joint_tickets"] = [
                i for i in result["joint_permitted"] if i not in timed_out
            ]
            ensure(
                [x[0] for x in self.release]
                == [v["released"] for v in result["delivered"]],
                "missed_handoff",
            )
            ensure(
                all(
                    ready <= deadline for _, _, ready, deadline in session.track.permits
                ),
                "invalid_motion_deadline",
            )
            result.update(
                journal=hd._plain(journal),
                per_stop=hd._plain(self.engine.log),
                frozen=self.engine.freeze_sha,
            )
            if session.report:
                result["review"] = hd._plain(
                    {
                        k: session.report.get(k)
                        for k in (
                            "reason",
                            "accepted",
                            "legacy_ok",
                            "continuity",
                            "detail",
                            "views",
                            "evidence",
                        )
                    }
                )
            return result
        finally:
            self.engine.check = None
            self.book.cut("closed")


def posted(result):
    journal = result["journal"]
    p = result["playback"]
    # The first deadline is one frame period after the producer starts.
    seconds = journal["posted_s"][-1] - (journal["entered_s"] - bridge.PERIOD)
    count = mr.COUNT - len(journal["late_posts"])
    ensure(seconds > 0 and count >= 0, "post_clock")
    truncated = dict(
        result,
        playback=dict(
            p,
            pipeline=dict(
                p["pipeline"],
                missed_decisions=journal["late_posts"],
                through_decision_hz=mr.COUNT / seconds,
            ),
        ),
    )
    out = timed.window(truncated)
    out.update(
        unit="schedule_to_post_not_display",
        stop_count=len(result["delivered"]),
        by_deadline=len(journal["shape_tickets"]),
        joint=len(journal["joint_tickets"]),
    )
    return out


def compare(doc, label, seal):
    ref = frozen(path(output(label), "counterfactual.json"), seal)
    unchanged(ref["versions"])
    prior, baseline, scan, meta = trial.verify(ref["planar"], ref["planar_sha"])
    check = ref["arms"]["rescue"]["review"]
    timeline = doc["hands_free"]["session"]
    ensure(meta["source"] == doc["binding"]["ready"] == ref["source"], "movie_mismatch")
    ensure(
        0 < len(doc["timeline"]) == mr.COUNT
        and doc["timeline"] == scan["timeline"]
        and timeline == scan["session"],
        "timeline_changed",
    )
    for burst, event in zip(doc["delivered"], timeline["events"], strict=True):
        ensure(
            (
                burst["generation"],
                burst["issued"],
                burst["first"],
                burst["last_live"],
                burst["released"],
            )
            == tuple(
                event[k] for k in ("generation", "issued", "first", "last", "seal")
            ),
            "receipt_mismatch",
        )
    before = doc.get("review", {})
    equal = {
        k: before.get(k) == check.get(k)
        for k in ("reason", "accepted", "legacy_ok", "continuity", "detail", "views")
    }
    return dict(
        sha256=seal,
        selection=True,
        same_plan=doc["frozen"] == check["detail"]["frozen"],
        checked=equal,
        identical=all(equal.values()) and doc["frozen"] == check["detail"]["frozen"],
    )


def room():
    import psutil

    gc.collect()
    for _ in range(50):
        if psutil.virtual_memory().available > 2530 * 1048576:
            break
        sleep(1.0)
    return seq.room()


def run(initial, ready, name, prediction, seal, scalar=False):
    ensure(sys.dont_write_bytecode and "movie_stage" not in sys.modules, "isolation")
    seq.room()
    suite = "movie_a"
    folder = mr.root(suite)
    shards = tuple(digest(mr.scope(folder, i)[0]) for i in range(len(mr.SHARDS)))
    files = dict(bridge.versions(False, True), **trial.versions())
    files.update(
        bridge.ledger.versions(Path(__file__), Path(timed.__file__), reader.SOURCE)
    )
    prefix = bridge.preflight(suite, initial, shards, ready)
    library = None
    if not scalar:
        reader.connect()
        library = digest(reader.names()[0])
    driver = Flow(prefix, packed=not scalar)
    result = driver.replay()
    result.update(driver.decoder.summary())
    result["window"] = timed.window(result)
    result["posted"] = posted(result)
    result["acceleration"] = dict(
        prebuilt_read7=library, identity_parallel=True, review_once=True, batched=True
    )
    print("SCHEDULE", result["posted"], flush=True)
    print("JOINT", result["journal"]["book"]["joint"], flush=True)
    # Open historical plans only after closing the driver. Never use grading
    # data to provide poses or stop boundaries to the replay.
    result["comparison"] = compare(result, prediction, seal)
    ensure(
        bridge._initial(suite) == initial
        and digest(mr.scope(folder, None)[0]) == ready,
        "changed_origin",
    )
    ensure(
        all(digest(mr.scope(folder, i)[0]) == h for i, h in enumerate(shards)),
        "changed_shards",
    )
    ensure(scalar or digest(reader.names()[0]) == library, "changed_reader")
    ensure("movie_stage" not in sys.modules, "unexpected_grading")
    unchanged(files)
    result.update(
        versions=files,
        decoder=bridge.PIPELINE,
        experiment="early_book",
        peak_mib=room(),
    )
    receipt = save(output(name, create=True), "live.json", result)
    print("COMPARE", result["comparison"], "peak", result["peak_mib"])
    print("LIVE", name, receipt)


if __name__ == "__main__":
    parser = ArgumentParser()
    for key in ("initial", "ready", "name", "prediction", "seal"):
        parser.add_argument(key)
    parser.add_argument("--scalar", action="store_true")
    run(**vars(parser.parse_args()))
