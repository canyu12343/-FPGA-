"""Compare identical verified corridor payloads. Dimensions are not passed to solvers."""
import argparse
import time
from dev_pixels import ROOT, Path, cv2, sha, store, stamp, require
from field_receipts import session, local
from field_registration import bursts
from hallway_replay import groups
import field_predict as first
from field_gauges import checkerboards
from geometry_v11 import measure as m, field_solve, precision_view, side_measure
from geometry_v11.field_lab import solve


METHODS = ("single", "lines", "walls", "top", "combined", "scale", "offset")


def versions():
    src = list((ROOT/"software/host_pc/geometry_v11/field_lab").glob("*.py"))
    native = [precision_view.line_fit.native, precision_view.line_fit.area,
              side_measure.wn, side_measure.sv, side_measure.kernel]
    require(precision_view.attach() and all(v.attach() for v in native), "prepare the workstation")
    src.extend([Path(__file__), Path(__file__).with_name("field_gauges.py")])
    return dict(core=first.versions(), lab={v.name: sha(v) for v in src},
                binary={v.MODULE.name: sha(v.MODULE) for v in native})


def pixel_core(frames, cam):
    """Replay just the pixel kernel. The old log has no locator status packet.

    The call deliberately measures geometry *conditional* on hardware admission.
    This is not a live locator receipt or an end-to-end acceptance.
    """
    from geometry_v10.signal_panel import check_signal
    f = frames[-1]
    _, dim, _, _, _ = check_signal(f["raw_left"], f["raw_right"], False)
    opts = dict(cam=cam, dim=bool(dim), loc_ok=True, loc_error=False)
    value = side_measure.solve(opts, f.tobytes())
    if not value.get("box"):
        raise ValueError(value.get("reason") or "no_solid")
    return value["box"], dict(last_only=True, conditional_on_locator=True)


def measurements(frames, cam, blanks, variants):
    digest = first.data_hash(frames)
    require(len(frames) == 8 and all(not f.flags.writeable for f in frames), "mutable record")
    row = solve.run(frames, cam, blanks)
    row["single"] = solve.shot(lambda: pixel_core(frames, cam))
    row["lines"] = solve.shot(lambda: (precision_view.solve(m.planes(frames[-1]), cam)["box"],
                                       dict(last_only=True)))
    for tag, model in (("scale", "similarity"), ("offset", "offset")):
        row[tag] = solve.shot(lambda: solve.sensitivity(row["combined"], cam, variants[model]))
    require(digest == first.data_hash(frames), "modified physical data")
    return dict(row, sensor_sha256=digest)


def predict(folder, earlier):
    base, other = session(folder), session(earlier)
    require(base != other and local(other/"field_index.json").is_file(), "distinct sessions required")
    source = versions()
    cv2.setNumThreads(1)
    variants, grid_info = checkerboards(other)
    refs, rows, branch = {}, {}, {}
    original = set()
    start = time.monotonic()
    for directory in (other, base):
        for key, frames, cam in bursts(directory, "empty_ref"):
            require(key not in refs and cam == variants["bound"], "duplicate or unbound reference")
            refs[key] = field_solve.Background(frames, cam)
            if directory == other:
                original.add(key)

    def evaluate(batch, role):
        key, frames, cam = batch
        require(key not in rows and cam == variants["bound"], "duplicate or unbound trial")
        allowed = original if role == "earlier" else refs
        bank = [v for k, v in refs.items() if k in allowed and k != key]
        rows[key] = measurements(frames, cam, bank, variants)
        branch[key] = role
        ready = [k for k in METHODS if "dims" in rows[key][k]]
        print(len(rows), key[:8], role, *ready, flush=True)

    for test in groups(earlier):
        if test[0] not in original:
            evaluate(test, "earlier")
    for directory in (other, base):
        for test in bursts(directory, "empty_ref"):
            evaluate(test, "empty")
    for test in bursts(base, "dev_tune"):
        evaluate(test, "measured")
    require(len(set(row["sensor_sha256"] for row in rows.values())) == len(rows), "duplicate payload")
    require(versions() == source and checkerboards(other) == (variants, grid_info),
            "pipeline changed during replay")
    path = local(base/"diagnostics"/("corridor_lab_"+stamp()+".json"))
    digest = store(path, dict(sources=source, methods=METHODS, rows=rows, branches=branch,
                       refs=sorted(refs), earlier_refs=sorted(original), earlier=earlier,
                       camera=variants, checkerboard=grid_info, development_only=True,
                       blind_opened=False, accuracy_verified=False))
    store(local(path.with_suffix(".seal.json")), dict(sha256=digest, methods=METHODS))
    print(path.name, digest, round(time.monotonic()-start, 3))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder")
    parser.add_argument("earlier")
    predict(**vars(parser.parse_args()))
