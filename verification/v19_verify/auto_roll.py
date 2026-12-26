"""27 available development bursts. No camera, file selector, labels or blind data.

There are only eight exposures per scene. All eight are needed to nominate
an anchor, leaving NO independent following exposure for a live vote. Keep
the reuse check separate, even when every one of those fits succeeds.
"""
import argparse
from collections import Counter
from hashlib import sha256
from pathlib import Path
import sys
from time import perf_counter

from dev_roll import CORE, DRIVER, ROOT, digest, np, require, samples, save, summary
from geometry_v11 import measure
from geometry_v11.optics import native
from geometry_v11.v19 import acquire


def sources(mode, archive=True):
    """Freeze the modules loaded by this mode, including lazy archive imports."""
    if archive:
        import studio_batch, portable_e97
        from geometry_v11 import turnaround, screen_profile, recovery_profile, highlight
    from geometry_v11.v19 import cold_kernel, discover_compact, discover_planes, discover_roof, session, tracked_kernel
    if mode == "refine":
        from geometry_v11.v19 import refine
    files = {Path(__file__), native.SOURCE, native.SO, native.TAG, tracked_kernel.SOURCE, cold_kernel.SOURCE}
    if cold_kernel.library() is not None:
        files.update(cold_kernel.paths())
    if tracked_kernel.library() is not None:
        files.add(tracked_kernel.MODULE)
    for module in tuple(sys.modules.values()):
        path = getattr(module, "__file__", None)
        if path:
            p = Path(path)
            if p.suffix == ".py" and any(p.is_relative_to(d) for d in
                       (CORE.parent, DRIVER, ROOT/"verification/v11_verify")):
                files.add(p)
    return {p.relative_to(ROOT).as_posix(): sha256(p.read_bytes()).hexdigest()
            for p in sorted(files)}


def run(frames, cam, mode, *, compact=False, temporal_guard=False):
    start = perf_counter()
    trace = {}
    try:
        initial = acquire.cold(frames, cam, trace=trace, uprights=True, compact=compact,
                               temporal_guard=temporal_guard)
        anchor = acquire.reviewed(initial, frames, mode)
        check = acquire.Confirm(anchor, frames[-1], None)
    except measure.NUMERIC as exc:
        miss = dict(reason=str(exc)[:72])
        trace["cold_ms"] = 1000.*(perf_counter()-start)
        return dict(auto=miss, last_reused=miss, trace=trace, checks=[])
    trace["cold_ms"] = 1000.*(perf_counter()-start)
    fits = []
    # Same-frame transfer test only. Never pass these data to session.Automatic,
    # which must require a distinct certificate and genuinely newer raw frames.
    for f in frames:
        planes = measure.planes(f)
        t = perf_counter()
        try:
            result = check.challenge(planes, None)
        except measure.NUMERIC as exc:
            result = dict(reason=str(exc)[:72])
        elapsed = 1000.*(perf_counter()-t)
        details = dict(ms=elapsed, reason=result.get("reason", "ok"), result=result)
        if "dims" in result:
            evidence = result["evidence"]
            require(result["fresh"] and not result["accuracy_verified"] and
                    np.count_nonzero(evidence["measured"]) >= 2 and
                    evidence["native_px"] < .30 and evidence["contour_px"] < .82,
                    "insufficient live evidence")
            details.update(dims=result["dims"], range_mm=result["rig_range_mm"])
        fits.append(details)
    return dict(auto=anchor.proposal, last_reused=result, trace=trace, checks=fits)


def main(mode, *, compact=False, temporal_guard=False):
    require(native.connect(), "build local native kernels first")
    source = sources(mode)
    rows = {}
    for token, frames, cam in samples():
        require(digest(frames) == token, "wrong order")
        rows[token] = run(frames, cam, mode, compact=compact, temporal_guard=temporal_guard)
    require(source == sources(mode), "source changed during measurement")
    cold = summary([r["trace"]["cold_ms"] for r in rows.values()])
    positive = [r for r in rows.values() if "dims" in r["auto"]]
    checks = [entry for r in positive for entry in r["checks"]]
    passed = Counter(r["reason"] for r in checks)
    jitter = []
    for r in positive:
        pts = np.asarray([[*e["dims"], e["range_mm"]] for e in r["checks"] if "dims" in e])
        if len(pts) == 8:
            jitter.append(100.*np.ptp(pts, axis=0)/np.median(pts, axis=0))
    result = dict(cold_ms=cold, positive_ms=summary([r["trace"]["cold_ms"] for r in positive]),
                  proposed=len(positive), recheck_ms=summary([e["ms"] for e in checks]),
                  checks_total=len(checks), checks=dict(passed), complete_bursts=len(jitter),
                  spread_p50_p95_pct=np.percentile(jitter, [50, 95], axis=0) if jitter else [],
                  exposures_available=8*len(rows), independent_after_nomination=0)
    if temporal_guard or compact:
        times = [r["trace"]["half_check_ms"]+r["trace"].get("review_half_check_ms", 0.)
                 for r in rows.values() if "half_check_ms" in r["trace"]]
        result["temporal_guard_ms"] = summary(times)
    print("development-only; REUSE, not live", result)
    save("auto_roll", dict(type="v19_auto_development", mode=mode, compact=compact, source=source,
                          temporal_guard=temporal_guard or compact,
                          methods=["auto", "last_reused"], rows=rows, summary=result,
                          development_only=True, board=False, blind=False,
                          independent_exposures_after_anchor=False, accuracy_verified=False))
    require(len(positive) >= 19 and len(checks) == 8*len(positive), "lost coverage")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--mode", choices=acquire.MODES, default="seed")
    parser.add_argument("--compact", action="store_true", help="optional dense folded-wall challenge")
    parser.add_argument("--temporal-guard", action="store_true", help="two-half surface veto only")
    args = parser.parse_args()
    main(args.mode, compact=args.compact, temporal_guard=args.temporal_guard)
