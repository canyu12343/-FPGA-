"""Regress sealed dev-only membership, denominators and checker stress modes."""
import csv
import tempfile
from field_score import verify, summarize, metric, Path, require, store, sha
from field_predict import select, METHODS, versions
from field_gauges import hypothesize
from field_registration import bursts


def reject(fn, text):
    try:
        fn()
    except ValueError as exc:
        require(text in str(exc), "wrong failure "+str(exc))
        return
    raise AssertionError("accepted "+text)


def test():
    miss = dict(reason="insufficient", ms=8.)
    first = dict(dims=[240., 120., 100.], xyz=[100., 0., 600.], volume_cm3=2880.,
                 ms=2., rig_range_mm=600., accuracy_verified=False)
    assert select(first, miss)["method"] == "wall"
    assert select(miss, first)["method"] == "lid"
    assert select(miss, miss)["reason"] == "no_observable_cuboid"
    assert select(first, dict(first, dims=[240., 100., 100.]))["reason"] == "independent_fits_disagree"
    label = dict(L_mm=240., W_mm=120., H_mm=100., dist_true_mm=600., dist_tier_mm=500)
    good = metric(label, first)
    require(good["pass_all"], "nominal size")
    fail = metric(label, dict(first, rig_range_mm=609.))
    require(fail["pass_sides"] and not fail["pass_all"], "lost range check")
    stats = summarize([dict(a=v) for v in (good, fail, metric(label, miss))],
                      ["empty"], dict(empty=dict(a=first)), "a")
    require([stats[k] for k in ("n", "candidates", "pass_sides", "pass_all")] == [3, 2, 2, 1]
            and stats["false_alarms"] == ["empty"], "wrong denominator")
    cam = dict(fx=600., baseline_mm=30., d_cx=0.)
    values = [(name, 20.2, 600.) for name in ["left"]*3+["center"]*3+["right"]*3]
    stress, info = hypothesize(cam, values, 20.)
    require(stress["bound"] == cam and abs(stress["offset"]["d_cx"]+.30) < 1.e-7
            and abs(info["scale"]-1./1.01) < 1.e-7, "disparity sign")
    reject(lambda: hypothesize(cam, values[:5], 20.), "spatial")
    # Reject a non-development split before resolving its path.
    reject(lambda: list(bursts(None, "prohibited")), "unknown input")
    with tempfile.TemporaryDirectory() as temp:
        root = Path(temp).resolve()
        key = "20000101_235959_000000"
        folder = root/"audit"/key
        folder.mkdir(parents=True)
        file = folder/"manifest_summary.csv"
        with file.open("x", encoding="utf-8", newline="") as f:
            csv.writer(f).writerows([["meta_sha256", "split"], ["x", "dev_tune"], ["y", "empty_ref"]])
        store(folder/"index.json", dict(measured_only=True, blind_opened=False, manifest=sha(file),
                                        empty=1, verified_development=1))
        version = versions()
        for n, subset in enumerate((["x", "y"], ["x"])):
            out = root/"diagnostics"/("field_models_20000101_235959_00000%d.json" % n)
            rows = {a: dict(sensor_sha256=a) for a in subset}
            sig = store(out, dict(methods=METHODS, versions=version, rows=rows, blanks=["y"],
                                  accuracy_verified=False, blind_opened=False, development_only=True))
            store(out.with_suffix(".seal.json"), dict(sha256=sig, methods=METHODS))
            if n == 0:
                assert verify(root, out.name, key)[2] == {"y"}
                with out.open("ab") as f:
                    f.write(b" ")
                reject(lambda: verify(root, out.name, key), "unsealed")
            else:
                reject(lambda: verify(root, out.name, key), "incomplete")
    print("PASS sealed membership, prediction tampering, competing hypotheses, calibration and denominator")


if __name__ == "__main__":
    test()
