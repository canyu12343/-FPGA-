"""One pinned, ungraded E97 development pass. Emit anonymous statistics only."""
import os

for variable in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS",
                 "NUMBA_NUM_THREADS", "OPENCV_FOR_THREADS_NUM"):
    os.environ[variable] = "1"
os.environ["OPENCV_OPENCL_RUNTIME"] = "disabled"

from collections import Counter
from hashlib import sha256
import json
from pathlib import Path
import sys

import cv2
import numpy as np

from pixel_warp import Panel
from round_robin import compare, edges
from surface_metric import Camera, Refusal, Surface, need

HERE = Path(__file__).resolve().parent
cv2.setNumThreads(1)


def native_panel(quad, camera, evidence):
    """Inset by 6 px. The old fitted depth never selects, clips or weights Q6."""
    mask = np.zeros((480, 640), np.uint8)
    cv2.fillConvexPoly(mask, np.rint(quad*32.).astype(np.int32), 1, shift=5)
    core = cv2.erode(mask, np.ones((13, 13), np.uint8),
                     borderType=cv2.BORDER_CONSTANT, borderValue=0)
    y, x = np.nonzero(core[::2, ::2])
    x, y = 2*x, 2*y
    values = evidence.med[:, y, x]
    need(values.dtype == np.uint16, "not_native_q6")
    good = (evidence.observed[1][y, x] & np.all(evidence.pairs[1:, y, x], axis=0)
            & np.all((values > 0) & (values < 6144), axis=0))
    return Surface.fit(camera, np.c_[x[good], y[good]], values[:, good])


def panels(frames, view, faces, camera, evidence, counters):
    """One shared crop per visit. All native coordinates stay in VGA space."""
    x = view.uv.reshape(-1, 2)
    need(len(frames) == 8 and np.all((x > 1.) & (x < [638., 478.])), "native_border")
    origin = np.maximum(0, np.floor(x.min(0)).astype(int) - 14)
    x0, y0 = origin
    x1, y1 = np.minimum([640, 480], np.ceil(x.max(0)).astype(int) + 15)

    def mean(samples, name):
        crop = sum(f[name][y0:y1, x0:x1].astype("f") for f in samples)
        crop /= len(samples)
        crop.flags.writeable = False
        return crop

    result = {}
    for face in faces:
        if face.roof:
            continue
        quad = view.uv[0, list(face.index)]
        try:
            surface = native_panel(quad, camera, evidence)
        except Refusal as exc:
            counters[str(exc)] += 1
            continue
        if not result:
            # The original direct matcher already uses L[0:2] and R[6:8].
            training = mean(frames[2:6], "left")
            held = mean(frames[6:], "left"), mean(frames[:2], "right")
        result[face.index] = Panel(quad, origin, training, held, surface)
        counters["usable"] += 1
    return result


def _digest(path):
    need(path.resolve() == path, "aliased_source")
    return sha256(path.read_bytes()).hexdigest()


def _guard(dr, stream, first):
    dr._guard(stream, first)
    native = stream.native
    for path in (Path(native.__file__), native.SO, native.TAG,
                 Path(sys.modules["udp_contest_v9"].__file__)):
        key = path.relative_to(dr.cov.ROOT).as_posix()
        need(_digest(path) == first["source"].get(key), "changed_native_input")
    sources = [HERE / name for name in ("field_probe.py", "pixel_warp.py", "round_robin.py",
                                        "surface_metric.py")]
    sources.extend((Path(dr.__file__), Path(dr.cov.__file__), native.SOURCE))
    return sha256("".join(_digest(path) for path in sources).encode("ascii")).hexdigest()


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
    need(stream.native.connect(), "verified_kernel_required")
    plan, maps, cam = stream.tr.setup()
    need(cam == first["camera"] and plan.digest == dr.cov._sealed(*dr.cov.VGA)["grid_digest"],
         "wrong_e97_grid")
    camera = Camera.read(cam)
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
            local = panels(frames, views[key], print_view.faces, camera,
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
    need(all(marks[p.i].isdisjoint(marks[p.j]) for p in links), "replayed_direct_pair")
    graph, association = edges(links, prepared)
    del prepared, marks
    room()
    report = compare(graph)
    need((report["direct_pairs"], report["triangles"], report["triangle_visits"],
          report["rotations"]) == (21, 14, 11, 42), "changed_direct_graph")
    need(_guard(dr, stream, first) == version, "changed_probe")
    report.update(kind="print_metric_v1", source_digest=version,
                  input_digests=[dr.cov.FIRST[1], dr.cov.VGA[1]], development_only=True,
                  blind=False, board=False, operator_confirmed=False, physical_identity=False,
                  publishable=False, accuracy_verified=False, independent_rotations=False,
                  checked_exposures=216, visits=len(keys), independent_shapes=len(views),
                  native_walls=dict(surfaces), associations=association, peak_mib=room())
    return report


if __name__ == "__main__":
    if sys.argv[1:] != ["--dev"] or not sys.dont_write_bytecode:
        raise SystemExit("Usage: python -B -X utf8 verification/v20_verify/print_metric/field_probe.py --dev")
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
