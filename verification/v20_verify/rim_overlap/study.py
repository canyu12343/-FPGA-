"""One sealed, serial E97 development pass. No live, grading or arbitrary input API."""
from argparse import ArgumentParser
from collections import Counter
import ctypes as ct
from hashlib import sha256
import json
import os
from pathlib import Path
import re
from statistics import median
import sys
from tempfile import NamedTemporaryFile

from schedule import POLICIES, project

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
BASE = ROOT/".sim_out/v20/rim_overlap"
ORIGINAL = "44c162decaf3001682bcd291a5910a16c8ab333474c47f89ee48355b613f47b9"
PIN = "3e96a18a32d0d0be49e369f4fe63d024552122fc3b5bde1e2893f2c5ec843545"


def need(ok, reason):
    if not ok:
        raise RuntimeError(reason)


def check(*, startup=False):
    peak = budget.check()  # Includes original >=7 GiB system commit guard.
    data = (ct.c_ulonglong*13)()
    k = budget.kernel
    affinity, system = ct.c_size_t(), ct.c_size_t()
    if (not k.K32GetPerformanceInfo(data, ct.sizeof(data))
            or not k.GetProcessAffinityMask(budget.process, ct.byref(affinity), ct.byref(system))):
        raise ct.WinError(ct.get_last_error())
    need(budget.LIMIT == 275*budget.MIB and affinity.value.bit_count() == 1
         and k.GetPriorityClass(budget.process) == 0x40, "lost_idle_or_affinity")
    free = data[5]*data[10]/1024**3
    if (startup and free <= 1.9) or free < 1.55:
        raise SystemExit("postpone_low_ram")
    return peak


def digest(data):
    return sha256(data).hexdigest()


def read(path):
    need(path.resolve() == path and path.is_file() and not path.is_symlink(), "unsafe_record")
    return path.read_bytes()


def save(path, body):
    """Non-overwriting publication on Windows. A torn temp cannot be resumed."""
    need(path.resolve() == path and path.parent.parent == BASE, "unsafe_destination")
    packed = p.payload(dict(body=body, sha256=digest(p.payload(body))))
    if not path.exists():
        with NamedTemporaryFile(dir=path.parent, prefix=".pending-", suffix=".tmp",
                                delete=False) as temp:
            temp.write(packed)
            temp.flush()
            os.fsync(temp.fileno())
        Path(temp.name).rename(path)
    need(read(path) == packed, "changed_record_or_source")
    return digest(packed)


def load(path):
    data = read(path)
    record = json.loads(data)
    need(p.payload(record) == data and set(record) == {"sha256","body"}
         and digest(p.payload(record["body"])) == record["sha256"], "bad_case_digest")
    return record["body"], digest(data)


def binding():
    import scipy
    files = [*HERE.glob("*.py"), Path(base.__file__), Path(p.d.__file__)]
    libs = [p.native.SO, p.cold_kernel.paths()[0], p.cold_math.artifacts()[0]]
    return dict(schema="e97-rim-overlap-1", original=ORIGINAL, ref=PIN, epoch=97,
                development_only=True, held_out=False, control="two_walls",
                bench=p.version(), code={f.relative_to(ROOT).as_posix():digest(read(f)) for f in files},
                dll={x.name:digest(read(x)) for x in libs}, rim=base.rim_native.identity(),
                python=sys.version, numpy=p.d.np.__version__, scipy=scipy.__version__,
                opencv=p.d.cv2.__version__)


def validate(time, original, index):
    need(all(time.get(k) == original.get(k) for k in
             ("exact", "checks", "candidates", "floor", "sides", "lid")), "baseline_disagrees")
    if not time.get("exact"):
        need("intervals" not in time, "unexpected_timing")
        return None
    need(time["first"] == ("fast" if index % 2 else "original")
         and min(time["fast_ms"], time["original_ms"]) > 0., "control_order")
    trace = time["intervals"]
    rim = trace["rim"]
    need(sum(x["reason"] is None for x in rim["rows"]) == rim["fits_ok"]
         and time["candidates"] == (-1 if rim["reason"] is not None else rim["fits_ok"]),
         "changed_refusal_count")
    return project(trace)


def prefix(path, head, pinned):
    """Bind a contiguous prefix before opening the first development window."""
    previous, seen, gap = head, {head}, False
    for i in range(27):
        dest = path/f"case{i:02d}.json"
        if not dest.exists():
            gap = True
            continue
        case, tag = load(dest)
        need(not gap and case["start"] == head and case["previous"] == previous
             and case["index"] == i, "broken_prefix")
        previous = tag
        seen.add(tag)
    need(pinned is None or pinned in seen, "resume_digest_not_in_prefix")
    need(not gap or not (path/"comparison.json").exists(), "sealed_case_missing")


def distrib(ns):
    if not ns:
        return None
    return dict(n=len(ns), median=median(ns)/1e6, total=sum(ns)/1e6, maximum=max(ns)/1e6)


def summary(cases):
    timed = [r for r in cases if r["projection"] is not None]
    trace = [r["time"]["intervals"] for r in timed]
    groups = {}
    for name, rows in (("comparable", timed),
                       ("final_ok", [x for x in timed if x["final_reason"] is None]),
                       ("final_rejected", [x for x in timed if x["final_reason"] is not None]),
                       ("all_27", cases)):
        groups[name] = {}
        for mode in POLICIES[1:]:
            gains = [r["projection"][mode] if r["projection"] is not None else
                     dict(gain_ns=0, gain_ceiling_ns=0, loans=0) for r in rows]
            groups[name][mode] = dict(gain_ms=distrib([r["gain_ns"] for r in gains]),
                ceiling_ms=distrib([r["gain_ceiling_ns"] for r in gains]),
                improved=sum(r["gain_ns"] > 0 for r in gains), loans=sum(r["loans"] for r in gains))
    return dict(windows=len(cases), timed=len(timed),
                status=Counter(r["status"] for r in cases),
                no_nomination=Counter(r["final_reason"] or "ok" for r in cases if r["projection"] is None),
                final=Counter(r["final_reason"] or "ok" for r in cases),
                sides=Counter(t["sides_reason"] or "ok" for t in trace),
                lid=Counter(t["lid_reason"] or "ok" for t in trace),
                generator=Counter(t["rim"]["reason"] or "ok" for t in trace),
                fit=Counter(row["reason"] or "ok" for t in trace for row in t["rim"]["rows"]),
                row_count=Counter(str(len(t["rim"]["rows"])) for t in trace),
                no_combine=sum(t["combine_ns"] is None for t in trace),
                direct_native_ms=distrib([x["time"]["fast_ms"]*1e6 for x in timed]),
                observer_abs_delta_ms=distrib([abs(x["time"]["fast_ms"]*1e6-t["rim"]["total_ns"])
                                              for x, t in zip(timed, trace, strict=True)]),
                stages_ms=dict(combine=distrib([t["combine_ns"] for t in trace if t["combine_ns"] is not None]),
                    after_combine=distrib([t["primary_ns"]-t["combine_ns"] for t in trace
                                           if t["combine_ns"] is not None]),
                    primary=distrib([t["primary_ns"] for t in trace]), lid=distrib([t["lid_ns"] for t in trace]),
                    **{k:distrib([t["rim"][k+"_ns"] for t in trace]) for k in ("prepare","tail","total")},
                    **{k:distrib([sum(r[k+"_ns"] for r in t["rim"]["rows"]) for t in trace])
                       for k in ("next","evaluate")}),
                projected=groups, peak={k:max(r["peak"][k] for r in cases) for k in cases[0]["peak"]})


def study(label, pinned):
    p.reserve()
    check()
    need(base.ORIGINAL == ORIGINAL and p.PIN == PIN and p.observations.ungraded(), "wrong_control")
    anchor = p.folder("dev_a")/"prediction.json"
    data = read(anchor)
    need(digest(data) == ORIGINAL, "changed_historical_control")
    old = json.loads(data)
    need(old["development_only"] is True and old["held_out"] is False and old["epoch"] == 97
         and old["ref"] == PIN and len(old["rows"]) == 27 and set(old["rows"]) == set(old["summary"]),
         "wrong_development_control")
    worker, kernels = base.Product(), p.cold_math.load()
    need(p.native.connect() and p.cold_kernel.library() and kernels and p.d.cv2.getNumThreads() == 1,
         "native_or_thread_configuration")
    path = BASE/label
    need(path.resolve() == path and not path.is_symlink(), "unsafe_label")
    need(pinned is None or (path/"start.json").exists(), "missing_resume_run")
    path.mkdir(parents=True, exist_ok=True)
    source = binding()
    head = previous = save(path/"start.json", source)
    prefix(path, head, pinned)
    print("START", head, flush=True)
    cases, parts, observed = [], [], set()
    inputs = iter(p.observations.samples())
    for i in range(27):
        check()
        key, frames, cam = next(inputs)
        check()
        need(p.observations.ungraded() and key in old["rows"] and key not in observed
             and len(frames) == 8 and p.d.digest(frames) == key, "unknown_exposure")
        observed.add(key)
        ref, original = (old[k][key]["two_walls"] for k in ("rows","summary"))
        identity = dict(start=head, previous=previous, index=i, key=key,
                        camera=digest(p.payload(cam)), decision=digest(p.payload(ref)),
                        final_reason=ref.get("reason"))
        dest = path/f"case{i:02d}.json"
        fresh = not dest.exists()
        if fresh:
            need(not (path/"comparison.json").exists() and
                 not any((path/f"case{j:02d}.json").exists() for j in range(i+1, 27)),
                 "noncontiguous_resume")
            value, times = p.arm(frames, cam, Compare(worker, kernels, bool(i % 2)), False)
            need(p.payload(value) == p.payload(ref) and p.d.digest(frames) == key
                 and p.observations.ungraded(), "decision_or_input_changed")
            proposal = validate(times, original, i)
            status = times["intervals"]["rim"]["status"] if proposal else "not_entered"
            save(dest, dict(identity, time=times, projection=proposal, status=status, peak=check()))
        case, previous = load(dest)
        need(all(case[k] == v for k,v in identity.items()) and
             case["projection"] == validate(case["time"], original, i), "invalid_resume")
        cases.append(case)
        parts.append(previous)
        print("measured" if fresh else "verified", i+1, case["status"], previous, flush=True)
        del frames
    check()
    need(next(inputs, None) is None and observed == set(old["rows"]) and p.observations.ungraded()
         and sum(x["projection"] is not None for x in cases) == 24 and source == binding()
         and digest(read(anchor)) == ORIGINAL and digest(read(path/"start.json")) == head
         and all(digest(read(path/f"case{i:02d}.json")) == h for i,h in enumerate(parts)),
         "incomplete_or_changed_run")
    stats = summary(cases)
    check()
    seal = save(path/"comparison.json", dict(start=head, reference=ORIGINAL, parts=parts, stats=stats,
                hardware_fps=False, measured_parallel=False, accuracy_verified=False, development_only=True))
    print("SEALED", seal, p.payload(stats).decode("ascii"), flush=True)


if __name__ == "__main__":
    ap = ArgumentParser(description=__doc__)
    ap.add_argument("label")
    ap.add_argument("--resume", metavar="SHA256", help="also require a previously printed start/case hash")
    args = ap.parse_args()
    label = args.label
    if not re.fullmatch("[a-z][a-z0-9_]{0,26}", label):
        ap.error("use a short lowercase run label")
    if args.resume and not re.fullmatch("[0-9a-f]{64}", args.resume):
        ap.error("expected a full lowercase SHA-256")
    need(sys.flags.no_user_site and sys.dont_write_bytecode and sys.flags.utf8_mode, "use -s -B -X utf8")
    sys.path[:0] = [str(HERE.parent/"recovery_match"), str(HERE.parent)]
    from rim_accelerate import budget
    budget.LIMIT = 275*budget.MIB
    budget.reserve()
    check(startup=True)
    from rim_native import replay as base
    sys.path.insert(0, str(HERE))
    from capture import Compare, p
    study(label, args.resume)
