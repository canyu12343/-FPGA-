"""Run with python -B -X utf8 verification/v20_verify/print_metric/pooled_probe.py --dev

One ungraded, serial, read-only E97 diagnostic. With fewer than three
original print components the only inputs are the two signed predictions.
No pixel replay or fit is attempted in that case. The output is anonymous.
"""
from collections import Counter
from hashlib import sha256
from itertools import combinations
import json
from pathlib import Path
import sys

import field_probe as fp  # fixes thread counts before NumPy and OpenCV load
import pooled
from surface_metric import Camera, Refusal, need


def _version(dr):
    files = (Path(__file__).resolve(), Path(pooled.__file__), Path(fp.__file__),
             Path(dr.__file__), Path(dr.cov.__file__))
    return sha256("".join(fp._digest(p) for p in files).encode("ascii")).hexdigest()


def preflight(expected):
    report = pooled.topology(expected)
    links = {frozenset(p) for p in expected}
    vertices = set().union(*links)
    triangles = [ijk for ijk in combinations(vertices, 3)
                 if all(frozenset(p) in links for p in combinations(ijk, 2))]
    need((len(links), len(triangles), len(set().union(*triangles))) == (21, 14, 11),
         "changed_direct_graph")
    if report["components"] < pooled.MIN_GROUPS:
        report.update(stopped="too_few_components", arms={})
    return report


def _run():
    sys.path.insert(0, str(fp.HERE.parent/"edge_switch"))
    import directed as dr

    initial = _version(dr)
    views, expected = dr.cov.read()
    report = preflight(expected)
    report.update(kind="print_component_holdout_v1", development_only=True,
                  board=False, blind=False, accuracy_verified=False, publishable=False,
                  operator_confirmed=False, physical_identity=False,
                  input_digests=[dr.cov.FIRST[1], dr.cov.VGA[1]], probe_digest=initial,
                  checked_exposures=0, direct_graph_reproduced=False)
    if "stopped" in report:
        return report

    import psutil
    sys.path.insert(0, str(fp.HERE.parent/"registration"))
    import observations as stream

    def room():
        mem = psutil.Process().memory_info()
        peak = getattr(mem, "peak_wset", mem.rss)/1048576
        dr.headroom(stream, peak)
        return round(peak, 2)

    room()
    first = dr.cov._sealed(*dr.cov.FIRST)
    signature = fp._guard(dr, stream, first)
    need(stream.native.connect(), "verified_kernel_required")
    plan, maps, cam = stream.tr.setup()
    need(cam == first["camera"] and plan.digest == dr.cov._sealed(*dr.cov.VGA)["grid_digest"],
         "wrong_e97_grid")
    camera = Camera.read(cam)
    keys, prints, prepared, seen, surfaces = [], [], [], set(), Counter()
    for key, frames, calibration in stream.samples():
        room()
        need(stream.ungraded() and key in first["rows"] and key not in keys and calibration == cam
             and len(frames) == 8 and all(not f.flags.writeable for f in frames)
             and not maps.flags.writeable and fp.np.array_equal(plan.plan, maps.ravel())
             and all(plan.check(f.tobytes()) == 0 for f in frames), "unverified_inputs")
        marks = {sha256(f[k].tobytes()).digest() for f in frames for k in ("raw_left", "raw_right")}
        need(len(marks) == 16 and marks.isdisjoint(seen), "replayed_raw_eye")
        seen.update(marks)
        row = first["rows"][key]
        local, print_view = {}, None
        if row["decision"]["scale"] != "no_independent_fit":
            need(key in views, "missing_sealed_geometry")
            print_view = dr._prints(frames, row["refine"], cam)
            local = fp.panels(frames, views[key], print_view.faces, camera,
                              stream.native.Evidence(frames), surfaces)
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
    graph, association = fp.edges(links, prepared)
    del prepared
    original = set(pooled.components(expected))
    replay = {frozenset(keys[k] for k in group) for group in pooled.components(graph)}
    need(original == replay, "component_drift")
    room()
    report.update(pooled.compare(graph))
    need(_version(dr) == initial and fp._guard(dr, stream, first) == signature, "changed_probe")
    report.update(checked_exposures=216, visits=len(keys), direct_graph_reproduced=True,
                  independent_shapes=len(views), native_walls=dict(surfaces),
                  associations=association, source_digest=signature, peak_mib=room())
    return report


if __name__ == "__main__":
    if sys.argv[1:] != ["--dev"] or not sys.dont_write_bytecode:
        raise SystemExit(__doc__.splitlines()[0])
    try:
        print(json.dumps(_run(), indent=2, allow_nan=False))
    except Exception as exc:
        trace = exc.__traceback__
        callers = []
        while trace.tb_next:
            callers.append([trace.tb_frame.f_code.co_name, trace.tb_lineno])
            trace = trace.tb_next
        reason = str(exc) if (isinstance(exc, Refusal) or
                              (type(exc).__name__ == "Rejected" and
                               str(exc) == "postpone_low_ram")) else type(exc).__name__
        print(json.dumps(dict(stopped=reason, function=trace.tb_frame.f_code.co_name,
                              line=trace.tb_lineno, callers=callers[-3:])), file=sys.stderr)
        raise SystemExit(1) from None
