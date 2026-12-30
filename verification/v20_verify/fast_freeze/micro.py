"""Bounded synthetic comparison. Run under the resource gate in README.md."""
from statistics import median
from time import perf_counter

from test_equal import printed, seal


def run(stops, fast):
    log = {}
    start = perf_counter()
    result = seal(stops, fast, log)
    log["total_ms"] = 1000. * (perf_counter() - start)
    log["numerical_ms"] = sum(log[k] for k in ("shape_ms", "fit_0_ms", "fit_1_ms"))
    log["matching_ms"] = sum(log[k] for k in ("match_0_ms", "match_1_ms", "holdout_ms"))
    return result, log


def main():
    stops = printed()
    old, _ = run(stops, False)
    new, _ = run(stops, True)
    assert old.payload == new.payload and old.digest == new.digest
    linked = new.unpack()["fits"]["linked"]
    assert linked["reason"] == linked["transfer"] == "ok"
    print("synthetic 3-stop / 1 CPU / serial identity / no LIVE or review")
    print("pair counts", [len(t) for t in linked["associations"]], "digest", new.digest)
    samples = {False: [], True: []}
    for k in range(6):
        for fast in (bool(k % 2), not bool(k % 2)):
            result, log = run(stops, fast)
            assert result.payload == old.payload
            samples[fast].append(log)
    for name in ("shape_ms", "fit_0_ms", "fit_1_ms", "numerical_ms",
                 "matching_ms", "identity_ms", "fit_ms", "total_ms"):
        a, b = (median(row[name] for row in series) for series in samples.values())
        print(f"{name:16s} baseline {a:7.3f}   candidate {b:7.3f}   {(b/a-1)*100:+6.1f}%")


if __name__ == "__main__":
    main()
