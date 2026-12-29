"""Falsify a common stereo offset using plane transfer, without metric labels."""
import os

for variable in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS",
                 "NUMBA_NUM_THREADS", "OPENCV_FOR_THREADS_NUM"):
    os.environ[variable] = "1"
os.environ["OPENCV_OPENCL_RUNTIME"] = "disabled"

from collections import Counter
from dataclasses import dataclass
from hashlib import sha256
import json
from pathlib import Path
import sys

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent), str(HERE.parent/"print_metric")]
from vanishing_transfer import lines, optical
import pixel_warp as warp
from surface_metric import Refusal, need

cv2.setNumThreads(1)
BUDGET = .06109   # Pre-existing 1 percent at 3 m on E97, pixels.


@dataclass(repr=False, frozen=True)
class Panel:
    quad: np.ndarray
    fit: lines.Plane
    chip: np.ndarray
    reserved: np.ndarray
    drift: float
    spatial: float

    def oriented(self, turns, check):
        # SQUARE is TL, TR, BR, BL. For a cyclic shift by one the old
        # top-right corner must become the new top-left, without mirroring.
        mapping = cv2.getPerspectiveTransform(warp.SQUARE,
                                              np.float32(np.roll(self.quad, -turns, axis=0)))
        return mapping, np.ascontiguousarray(np.rot90(self.reserved if check else self.chip, turns))


def _chip(quad, image):
    m = cv2.getPerspectiveTransform(warp.SQUARE, np.float32(quad))
    return cv2.warpPerspective(image, m, (warp.SIDE, warp.SIDE),
                               flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP)


def _panels(frames, view, faces, d_cx, counts):
    # Only the two middle halves supply metric samples. No disparity,
    # right corner or projected depth is ever passed to the matcher.
    left, right = (np.stack([f[k] for f in frames[2:6]]) for k in ("left", "right"))
    a, b = (np.mean([f["left"] for f in pair], axis=0, dtype=np.float32)
            for pair in (frames[:2], frames[6:]))
    panels = {}
    for face in faces:
        quad = view.uv[0, list(face.index)]
        name = "roof" if face.roof else "wall"
        row = optical.observe(left, right, quad, d_cx)
        counts[name+"_"+row["reason"]] += 1
        if not row["ok"]:
            if row["reason"] == "half_rejected":
                counts.update("half_"+row["stats"]["half%d_status" % k] for k in (0, 1))
            continue
        anchors = row["xy"]
        spread = np.c_[anchors, np.ones(len(anchors))]@(row["holdout_coeff"]-row["coeff"]).T
        panels[tuple(face.index)] = Panel(
            quad, lines.Plane(row["coeff"], anchors), _chip(quad, a), _chip(quad, b),
            float(row["stats"]["half_p90_px"]), float(np.percentile(abs(spread), 90)))
    return panels


def _warp(a, b, turns, check=False):
    ma, x = a.oriented(0, check)
    mb, y = b.oriented(turns, check)
    return mb @ warp.register(x, y) @ np.linalg.inv(ma)


def _find(panels, order):
    for k in range(4):
        ids = tuple(order[-k:]+order[:-k])
        if ids in panels:
            return panels[ids], k
    return None, None


def _collect(pairs, panels):
    counts, used = Counter(), set()
    train, reserved = [], []
    for p in pairs:
        for m in p.patches:
            counts["matched_prints"] += 1
            a, k = _find(panels[p.i], m.first)
            b, n = _find(panels[p.j], m.second)
            if a is None or b is None:
                counts["missing_optical_plane"] += 1
                continue
            need(k == 0, "changed_first_orientation")
            try:
                edge = lines.Link(p.i, p.j, a.fit, b.fit, _warp(a, b, n))
                lines.evaluate([edge], 0.)
            except Refusal as exc:
                counts["fit_"+str(exc)] += 1
                continue
            except ValueError:
                counts["no_mutual_support"] += 1
                continue
            # Do not remove a train link when the challenge fails.
            train.append(edge)
            used.update((id(a), id(b)))
            try:
                e = lines.Link(p.i, p.j, a.fit, b.fit, _warp(a, b, n, True))
                lines.evaluate([e], 0.)
                reserved.append(e)
            except Refusal as exc:
                counts["reserved_"+str(exc)] += 1
            except ValueError:
                counts["reserved_support"] += 1
    seen = [v for group in panels for v in group.values() if id(v) in used]
    return train, reserved, seen, counts


def _components(edges):
    sets = []
    for e in edges:
        group = {e.i, e.j}
        for component in list(sets):
            if component & group:
                sets.remove(component)
                group |= component
        sets.append(group)
    return sets


def _loo(edges, component=False):
    tests = (_components(edges) if component
             else [{k} for k in sorted({x for e in edges for x in (e.i, e.j)})])
    fits, improved, failed = [], [], Counter()
    for omit in tests:
        train = [e for e in edges if not omit.intersection((e.i, e.j))]
        hold = [e for e in edges if omit.intersection((e.i, e.j))]
        r = lines.audit(train, budget_px=BUDGET)
        if not r["ok"]:
            failed[r["reason"]] += 1
            continue
        fits.append(r["bias_px"])
        zero, proposal = (lines.evaluate(hold, v) for v in (0., r["bias_px"]))
        improved.append(bool(proposal["rms_px"] < zero["rms_px"]))
    return dict(groups=len(tests), fitted=len(fits), gains=sum(improved),
                spread_px=float(np.ptp(fits)) if len(fits) >= 2 else None,
                failures=dict(failed))


def compare(train, reserved, seen, total_pairs):
    fit = lines.audit(train, budget_px=BUDGET)
    check = lines.audit(reserved, budget_px=BUDGET)
    held, groups = _loo(train), _loo(train, True)
    timing = max((a.drift for a in seen), default=None)
    spatial = max((a.spatial for a in seen), default=None)
    flags = []
    if not train or fit["pairs"] != total_pairs:
        flags.append("incomplete_print_graph")
    if len(train) != len(reserved):
        flags.append("incomplete_challenge")
    if timing is None or max(timing, spatial) > BUDGET:
        flags.append("unstable_plane")
    if not fit["ok"] or not check["ok"]:
        flags.append("not_identifiable")
    else:
        if not fit["resolved_from_zero"] or not check["resolved_from_zero"]:
            flags.append("zero_consistent")
        if abs(fit["bias_px"]-check["bias_px"]) > BUDGET:
            flags.append("warp_sensitive")
    for trial, count, code in ((held, 3, "visit"), (groups, 2, "component")):
        if (trial["groups"] < count or trial["gains"] != trial["groups"]
                or trial["spread_px"] is None or trial["spread_px"] > BUDGET):
            flags.append("unstable_or_no_"+code+"_gain")
    return dict(train=fit, different_left_exposures=check, leave_one_visit_out=held,
                leave_one_component_out=groups, linked_panels=len(seen),
                spatial_worst_p90_px=spatial, temporal_worst_p90_px=timing,
                reasons=flags, warrants_independent_calibration=not flags,
                apply_offset=False, publishable=False)


def _guard(dr, stream, first):
    dr._guard(stream, first)
    names = (__file__, lines.__file__, optical.__file__, warp.__file__,
             sys.modules["surface_metric"].__file__, dr.__file__, dr.cov.__file__)
    return sha256(b"".join(sha256(Path(n).read_bytes()).digest() for n in names)).hexdigest()


def _run():
    # No arbitrary source path, recursive data discovery, score or model export.
    import psutil
    sys.path[:0] = [str(HERE.parent/"edge_switch"), str(HERE.parent/"registration")]
    import directed as dr
    import observations as stream

    def room():
        mem = psutil.Process().memory_info()
        peak = getattr(mem, "peak_wset", mem.rss)/1048576
        dr.headroom(stream, peak)
        return round(peak, 2)

    room()
    views, expected = dr.cov.read()
    first = dr.cov._sealed(*dr.cov.FIRST)
    version = _guard(dr, stream, first)
    plan, maps, cam = stream.tr.setup()
    need(cam == first["camera"] and plan.digest == dr.cov._sealed(*dr.cov.VGA)["grid_digest"],
         "wrong_e97_grid")
    d_cx = float(cam['d_cx'])
    keys, prints, prepared, marks, surfaces = [], [], [], [], Counter()
    for key, frames, calibration in stream.samples():
        room()
        need(stream.ungraded() and key in first["rows"] and key not in keys and calibration == cam
             and len(frames) == 8 and all(not f.flags.writeable for f in frames)
             and not maps.flags.writeable and np.array_equal(plan.plan, maps.ravel())
             and all(plan.check(f.tobytes()) == 0 for f in frames), "unverified_inputs")
        row = first["rows"][key]
        eligible = row["decision"]["scale"] != "no_independent_fit"
        need(not eligible or key in views, "missing_sealed_geometry")
        fingerprint = frozenset(sha256(f[k].tobytes()).digest() for f in frames
                                for k in ("raw_left", "raw_right"))
        need(len(fingerprint) == 16, "replayed_raw_eye")
        marks.append(fingerprint)
        local, print_view = {}, None
        if eligible:
            print_view = dr._prints(frames, row["refine"], cam)
            local = _panels(frames, views[key], print_view.faces, d_cx, surfaces)
        keys.append(key)
        prints.append(print_view)
        prepared.append(local)
        del frames, local, print_view
    need(len(keys) == 27 and set(keys) == set(first["rows"]), "changed_roll")
    room()
    links = dr.faces.links(prints)
    del prints
    dr._bind(keys, links, expected)
    dr._graph(views, keys, links)
    need(all(marks[p.i].isdisjoint(marks[p.j]) for p in links), "replayed_direct_pair")
    need(len(links) == 21, "unexpected_direct_links")
    train, reserved, seen, counts = _collect(links, prepared)
    del prepared, marks
    room()
    report = compare(train, reserved, seen, len(links))
    need(_guard(dr, stream, first) == version, "changed_probe")
    report.update(kind="plane_transfer_v1", source_digest=version,
                  input_digests=[dr.cov.FIRST[1], dr.cov.VGA[1]], development_only=True,
                  blind=False, board=False, physical_identity=False, accuracy_verified=False,
                  checked_exposures=216, visits=len(keys), independent_shapes=len(views),
                  optical_observations=dict(surfaces), matched_print_pairs=len(links),
                  associations=dict(counts), peak_mib=room())
    return report


if __name__ == "__main__":
    if sys.argv[1:] != ["--dev"] or not sys.dont_write_bytecode:
        raise SystemExit("Usage: python -B -X utf8 verification/v20_verify/vanishing_transfer/transfer.py --dev")
    try:
        print(json.dumps(_run(), indent=2, allow_nan=False))
    except Exception as exc:
        # Never surface a private path, input key or raw exception body.
        trace = exc.__traceback__
        while trace.tb_next:
            trace = trace.tb_next
        reason = str(exc) if isinstance(exc, Refusal) else type(exc).__name__
        print(json.dumps(dict(stopped=reason, function=trace.tb_frame.f_code.co_name,
                              line=trace.tb_lineno)), file=sys.stderr)
        raise SystemExit(1) from None
