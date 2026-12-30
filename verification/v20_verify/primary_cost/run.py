"""Sealed single-pass primary costs. Only the 27 anonymous E97 dev controls."""
from argparse import ArgumentParser
import json
from pathlib import Path
import re
import sys

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent/"rim_overlap"), str(HERE.parent/"recovery_match"), str(HERE.parent)]
import study as seal
from study import check, digest, load, need, read, save
from costs import forecast, report


def binding():
    return dict(seal.binding(), schema="e97-primary-cost-1",
                local={f.name:digest(read(f)) for f in HERE.glob("*.py")})


def validate(timing, original):
    # "exact" in the old paired experiment means that both calls were made.
    # Here there is one native call; entry, counts and decisions are checked.
    need(("ns" in timing) == bool(original.get("exact")) and
         all(timing.get(k) == original.get(k) for k in
             ("checks", "candidates", "floor", "sides", "lid")), "baseline_disagrees")
    if "ns" not in timing:
        return None
    ns = timing["ns"]
    need(sum(w["ns"] for w in ns["witnesses"]) == ns["witness"] <= ns["adjudicate"]
         and (timing["candidates"] < 0) == (timing["rim_reason"] is not None),
         "inconsistent_timing")
    return forecast(ns)


def run(label, pinned):
    p.reserve()
    check()
    need(base.ORIGINAL == seal.ORIGINAL and p.PIN == seal.PIN and p.observations.ungraded(),
         "wrong_control")
    anchor = p.folder("dev_a")/"prediction.json"
    data = read(anchor)
    need(digest(data) == seal.ORIGINAL, "changed_historical_control")
    old = json.loads(data)
    need(old["development_only"] is True and old["held_out"] is False and old["epoch"] == 97
         and old["ref"] == seal.PIN and len(old["rows"]) == 27
         and set(old["rows"]) == set(old["summary"]), "wrong_development_control")
    worker, kernels = base.Product(), p.cold_math.load()
    need(p.native.connect() and p.cold_kernel.library() and kernels and p.d.cv2.getNumThreads() == 1,
         "native_or_thread_configuration")
    path = seal.BASE/label
    need(path.resolve() == path and not path.is_symlink(), "unsafe_label")
    need(pinned is None or (path/"start.json").exists(), "missing_resume_run")
    path.mkdir(parents=True, exist_ok=True)
    source = binding()
    head = previous = save(path/"start.json", source)
    seal.prefix(path, head, pinned)
    print("START", head, flush=True)
    cases, parts, seen = [], [], set()
    inputs = iter(p.observations.samples())
    for i in range(27):
        check()
        key, frames, cam = next(inputs)
        check()
        need(p.observations.ungraded() and key in old["rows"] and key not in seen
             and len(frames) == 8 and p.d.digest(frames) == key, "unknown_exposure")
        seen.add(key)
        ref, original = (old[k][key]["two_walls"] for k in ("rows", "summary"))
        identity = dict(start=head, previous=previous, index=i, key=key,
                        camera=digest(p.payload(cam)), decision=digest(p.payload(ref)),
                        final_reason=ref.get("reason"))
        dest = path/f"case{i:02d}.json"
        fresh = not dest.exists()
        if fresh:
            need(not (path/"comparison.json").exists() and
                 not any((path/f"case{j:02d}.json").exists() for j in range(i+1, 27)),
                 "noncontiguous_resume")
            value, timing = p.arm(frames, cam, Probe(worker, kernels, False), False)
            need(p.payload(value) == p.payload(ref) and p.d.digest(frames) == key
                 and p.observations.ungraded(), "decision_or_input_changed")
            save(dest, dict(identity, time=timing, projection=validate(timing, original), peak=check()))
        case, previous = load(dest)
        need(all(case[k] == v for k,v in identity.items()) and
             case["projection"] == validate(case["time"], original), "invalid_resume")
        cases.append(case)
        parts.append(previous)
        print("measured" if fresh else "verified", i+1, previous, flush=True)
        del frames
    check()
    need(next(inputs, None) is None and seen == set(old["rows"]) and p.observations.ungraded()
         and sum(x["projection"] is not None for x in cases) == 24 and source == binding()
         and digest(read(anchor)) == seal.ORIGINAL and digest(read(path/"start.json")) == head
         and all(digest(read(path/f"case{i:02d}.json")) == h for i,h in enumerate(parts)),
         "incomplete_or_changed_run")
    stats = report(cases)
    check()
    tag = save(path/"comparison.json", dict(start=head, reference=seal.ORIGINAL, parts=parts,
               stats=stats, hardware_fps=False, measured_parallel=False, accuracy_verified=False,
               development_only=True, paired_candidate_replay=False))
    print("SEALED", tag, p.payload(stats).decode("ascii"), flush=True)


if __name__ == "__main__":
    ap = ArgumentParser(description=__doc__)
    ap.add_argument("label", type=str)
    ap.add_argument("--resume", metavar="SHA256")
    args = ap.parse_args()
    need(re.fullmatch("[a-z][a-z0-9_]{0,26}", args.label), "invalid_label")
    need(args.resume is None or re.fullmatch("[0-9a-f]{64}", args.resume), "invalid_digest")
    need(sys.flags.no_user_site and sys.dont_write_bytecode and sys.flags.utf8_mode
         and hasattr(sys, "monitoring"), "use CPython 3.12+ -s -B -X utf8")
    # Supply the same startup dependencies to the verification envelope as
    # its CLI. Only its output root changes. No function is replaced.
    from rim_accelerate import budget
    seal.budget = budget
    budget.LIMIT = 275*budget.MIB
    budget.reserve()
    check(startup=True)
    from rim_native import replay as base
    seal.base, seal.p = base, base.p
    seal.BASE = seal.ROOT/".sim_out/v20/primary_cost"
    sys.path.insert(0, str(HERE))
    from main_probe import Probe, p
    need(p is base.p, "benchmark_module_mismatch")
    run(args.label, args.resume)
