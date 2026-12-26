"""Bounded same-process E97 A/B. Only aggregate timing and equivalence leave RAM."""
import argparse
from collections import Counter, defaultdict
from concurrent.futures import CancelledError, ThreadPoolExecutor, wait
from contextlib import contextmanager
import ctypes as ct
from datetime import datetime
from hashlib import sha256
import json
import os
from pathlib import Path
import sys
from threading import Event, get_ident
from time import perf_counter_ns as clock
import zlib

import metric_runtime


@contextmanager
def bounded():
    """Cap only this offline process, including the archive's own loader."""
    if os.name != "nt":
        raise RuntimeError("requires a Windows verification process")
    api = ct.windll.kernel32
    proc = ct.c_void_p(-1)
    previous, system = ct.c_size_t(), ct.c_size_t()
    if not api.GetProcessAffinityMask(proc, ct.byref(previous), ct.byref(system)):
        raise RuntimeError("cannot read process affinity")
    ids = [i for i in range(previous.value.bit_length()) if (previous.value >> i) & 1]
    if len(ids) < 3:
        raise RuntimeError("three logical CPUs required")
    mask = sum(1 << i for i in (ids[::-2] if len(ids) >= 5 else ids[::-1])[:3])
    if not api.SetProcessAffinityMask(proc, ct.c_size_t(mask)):
        raise RuntimeError("cannot bound process affinity")
    try:
        yield
    finally:
        if not api.SetProcessAffinityMask(proc, previous):
            raise RuntimeError("cannot restore process affinity")


PERIOD = round(1.e9/42.04)


def check_controls(w, helper):
    """No inputs or timeouts for the solver. Events force each test interleaving."""
    caller = get_ident()
    counts = Counter()

    def ready(event):
        w.check(event.wait(10.), "event timeout in branch checks")

    for case in ("pre_cancel", "active_cancel", "left", "right", "both", "ok"):
        stop, started, release, drained = Event(), Event(), Event(), Event()
        entered = []
        if case == "pre_cancel":
            stop.set()

        def left():
            entered.append(0)
            ready(started)
            if case == "active_cancel":
                stop.set()
            release.set()
            if case in ("left", "both"):
                raise ArithmeticError("primary")
            return 0

        def right():
            entered.append(1)
            try:
                w.check(caller != get_ident(), "same-thread helper")
                started.set()
                ready(release)
                if case in ("right", "both"):
                    raise LookupError("secondary")
                return 1
            finally:
                drained.set()

        try:
            pair = w.dual(helper, stop, left, right, {}, "checks")
        except CancelledError:
            w.check(case in ("pre_cancel", "active_cancel"), "unexpected cancellation")
        except ArithmeticError as exc:
            w.check(case in ("left", "both") and str(exc) == "primary", "primary priority")
        except LookupError as exc:
            w.check(case == "right" and str(exc) == "secondary", "secondary propagation")
        else:
            w.check(case == "ok" and pair == (0, 1), "unexpected result published")
        if case == "pre_cancel":
            w.check(not entered, "cancelled before submission")
        else:
            w.check(drained.is_set() and sorted(entered) == [0, 1], "unjoined helper")
        w.check(helper.submit(get_ident).result(10.) != caller, "helper not reusable")
        counts[case] += 1
    return dict(counts)


def scan(w, kernel, packed):
    raw, checksum = packed
    w.check(zlib.crc32(raw) == checksum, "memory checksum")
    view = w.np.frombuffer(raw, w.acquire.DTYPE).reshape(480, 640)
    frame = {name: view[name] for name in w.acquire.DTYPE.names}
    frame["raw"] = raw
    inspected = kernel.scan(frame, w.measure.planes(frame))
    w.check(inspected is not None and inspected.attached, "memory scan")
    return inspected


def foreground(w, worker, helper, frames, cam, kernel, packed, expected, variant):
    """Latest-only periodic load probe. No network packets or synthetic identities."""
    stop = Event()
    observed = []
    launch = clock()
    job = worker.submit(w.run, frames, dict(cam), helper, stop, variant)
    next_slot = 1
    try:
        while not job.done():
            now = clock()
            due = launch+next_slot*PERIOD
            if now < due:
                wait((job,), timeout=(due-now)*1.e-9)
                continue
            slot = (now-launch)//PERIOD
            due = launch+slot*PERIOD
            i = (slot-1) % len(packed)
            inspection = scan(w, kernel, packed[i])
            w.check(inspection == expected[i], "changed concurrent monitor output")
            end = clock()
            observed.append((slot, (now-due)/1e6, (end-now)/1e6, (end-due)/1e6))
            next_slot = slot+1
        result, report, audit, start, end = job.result()
    except BaseException:
        stop.set()
        if not job.cancel():
            wait((job,))
        raise
    slots = (end-launch)//PERIOD
    samples = [(a, b, c) for k, a, b, c in observed if k <= slots]
    report.update(dispatch_ms=(start-launch)/1e6, elapsed_ms=(end-launch)/1e6)
    return result, report, audit, slots, samples


def summarize(d, rows):
    fields = defaultdict(list)
    for row in rows:
        for key, value in row.items():
            fields[key].append(value)
    out = dict(n=len(rows), above_800=sum(r["elapsed_ms"] >= 800 for r in rows),
               over_2s=sum(r["elapsed_ms"] > 2000 for r in rows),
               timing={k: d.summary(t) for k, t in fields.items()})
    for key in ("floor", "search"):
        if key+"_sum_cpu_ms" in fields:
            out[key+"_cpu_to_wall"] = round(sum(fields[key+"_sum_cpu_ms"]) /
                                            sum(fields[key+"_wall_ms"]), 4)
    return out


def pressure(d, records):
    slots = sum(t[0] for t in records)
    samples = [item for _, values in records for item in values]
    ontime = sum(t[2] < PERIOD/1e6 for t in samples)
    return dict(slots=slots, served=len(samples), skipped=slots-len(samples),
                late=len(samples)-ontime, missed=slots-ontime, ontime=ontime,
                ontime_pct=round(100.*ontime/slots, 3) if slots else None,
                wake_ms=d.summary([a for a, _, _ in samples]),
                service_ms=d.summary([b for _, b, _ in samples]),
                response_ms=d.summary([c for _, _, c in samples]),
                peak_response_p99_ms=round(float(d.np.percentile(
                    [c for _, _, c in samples], 99)), 3) if samples else None)


def source(d, fast):
    from geometry_v11.optics import native
    from geometry_v11.v19 import cold_kernel
    paths = {Path(__file__), Path(__file__).with_name("cold_parallel_work.py"),
             Path(__file__).with_name("cold_compare.py"), Path(metric_runtime.__file__),
             Path(d.__file__), native.SOURCE, native.SO, native.TAG,
             cold_kernel.SOURCE, *cold_kernel.paths(), fast.SOURCE, fast.MODULE, fast.STAMP}
    paths.update(Path(m.__file__) for k, m in tuple(sys.modules.items())
                 if k.startswith("geometry_v11.") and getattr(m, "__file__", None))
    return {p.relative_to(d.ROOT).as_posix(): sha256(p.read_bytes()).hexdigest()
            for p in sorted(paths)}


def save(d, variant, data):
    folder = d.OUT/"cold_parallel"
    d.require(folder.resolve() == folder, "redirected output")
    folder.mkdir(parents=True, exist_ok=True)
    name = variant+"_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f")+".json"
    payload = json.dumps(data, allow_nan=False, sort_keys=True, separators=(",", ":")).encode()
    path = folder/name
    with path.open("xb") as f:
        f.write(payload)
    with path.with_suffix(".sha256").open("x", encoding="ascii") as f:
        f.write(sha256(payload).hexdigest()+"\n")
    print("SAVED", name, flush=True)


def experiment(variant):
    # The sanctioned loader owns its existing per-process numerical settings.
    import cold_parallel_work as w
    import dev_roll as d
    from geometry_v11.v19 import cold_kernel, fast_track

    with ThreadPoolExecutor(max_workers=1, thread_name_prefix="nomination") as helper:
        controls = check_controls(w, helper)
        print("CONTROLS", controls, flush=True)
        if variant == "checks":
            return
        kernel = fast_track.connect()
        w.check(w.native.connect() and cold_kernel.library() is not None and
                kernel is not None, "missing checked local build")
        # Drain the existing archive prefetch completely before measuring either arm.
        samples = list(d.samples())
        w.check(len(samples) == 27, "development roll incomplete")
        before = source(d, fast_track)
        print("READY", len(samples), "peak_MiB", metric_runtime.peak_mib(), flush=True)
        order = ("serial", variant)
        rows, loads = defaultdict(list), defaultdict(list)
        votes, delta = Counter(), defaultdict(list)
        with ThreadPoolExecutor(max_workers=1, thread_name_prefix="first_model") as worker:
            w.check(worker.submit(get_ident).result() != helper.submit(get_ident).result(),
                    "worker isolation")
            for i, (digest, frames, cam) in enumerate(samples):
                w.check(d.digest(frames) == digest, "input changed")
                raw = tuple(f.tobytes() for f in frames)
                packed = tuple((r, zlib.crc32(r)) for r in raw)
                expected = tuple(scan(w, kernel, p) for p in packed)
                pair = {}
                for arm in order[::(-1 if i % 2 else 1)]:
                    answer, report, audit, slots, records = foreground(
                        w, worker, helper, frames, cam, kernel, packed, expected, arm)
                    pair[arm] = answer, report, audit
                    loads[arm].append((slots, records))
                    w.check(d.digest(frames) == digest, "modified burst")
                a, b = (pair[k][0] for k in order)
                w.compare(a, b, "decision")
                w.verify_pair(pair[variant][2], frames, cam)
                w.check(d.digest(frames) == digest, "modified audit input")
                decision = a["decision"]
                kind = "accepted" if decision == "ok" else "rejected"
                votes[decision] += 1
                for arm in order:
                    rows[arm, "all"].append(pair[arm][1])
                    rows[arm, kind].append(pair[arm][1])
                diff = pair["serial"][1]["elapsed_ms"]-pair[variant][1]["elapsed_ms"]
                for key in ("all", kind):
                    delta[key].append(diff)
                if (i+1) % 5 == 0 or i in (0, 26):
                    print("VERIFIED", i+1, "elapsed_ms_p50",
                          [d.summary([t["elapsed_ms"] for t in rows[k, "all"]])[0]
                           for k in order], flush=True)
                del pair, audit
        after = source(d, fast_track)
        w.check(all(after[k] == sha for k, sha in before.items()), "source changed")
        out = dict(source=after, controls=controls, logical_cpus=3, variant=variant,
                   percentiles=[50, 90, 95, 100], decisions=dict(votes),
                   equal_final=len(samples), equal_pairs=len(samples),
                   period_ns=PERIOD, peak_mib=metric_runtime.peak_mib(),
                   gain_ms={k: d.summary(v) for k, v in delta.items()},
                   wins={k: sum(t > 0 for t in v) for k, v in delta.items()})
        for arm in order:
            out[arm] = {key: summarize(d, rows[arm, key])
                        for key in ("all", "accepted", "rejected")}
            out[arm]["pressure"] = pressure(d, loads[arm])
            print(arm, out[arm]["all"]["timing"]["elapsed_ms"],
                  out[arm]["pressure"], flush=True)
        print("RESULT", out["decisions"], out["wins"], out["gain_ms"], flush=True)
        save(d, variant, out)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--variant", choices=("search", "floor", "both", "checks"),
                        default="search")
    with bounded():
        experiment(parser.parse_args().variant)
