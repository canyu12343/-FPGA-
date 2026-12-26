"""Wire/COM9 accounting oracles using only synthetic timestamps and counters."""
from copy import deepcopy

from dev_roll import require
import panel_watch
import wire_watch


def reject(fn, *args):
    try:
        fn(*args)
    except ValueError:
        return
    raise AssertionError("accepted an unverifiable interval")


def test_wire():
    rows = [[i, i+.01, 800*i, 10*i, 2*i, i//4, (80.+i), (24-i)*1048576] for i in range(13)]
    rx = [(i, 109+i) for i in range(13)]
    r = wire_watch.inside(rows, .1, 11.6, rx)
    require(r["seconds"] == 10 and r["driver_discards"] == 20 and
            r["packets_received"] == 100 and r["bytes_received"] == 8000 and
            r["receive_errors"] == 2 and r["intervals_with_discards"] == 10 and
            r["complete"] == 10 and r["available_min_mib"] == 13 and
            r["cpu_busy_median_pct"] == 86.5, "wrong interior window")
    old = wire_watch.inside([s[:6] for s in rows], .1, 11.6, rx)
    require(old == {k:v for k,v in r.items() if k not in
                    ("available_min_mib", "cpu_busy_median_pct")}, "legacy evidence changed")
    for col,bad in ((0, 10.), (1,6.01), (2,0), (3,1), (4,1), (5,-1), (6,110.), (7,-1)):
        trial = deepcopy(rows)
        trial[5][col] = bad
        reject(wire_watch.inside, trial, .1,11.6,rx)
    reject(wire_watch.inside, rows, .1, 1.5, rx)


def test_panel():
    packets = [dict(entered=i, finished=i+.01) for i in range(15)]
    counts = dict(host_elapsed_s=14., raster_hz_host=60., preview_hz_host=42.,
                  deltas={},internal_ok=True,errors={})
    frames = [(i, i+1024) for i in range(14)]
    shown = {1024, 1028, 1032, 1034}
    ids = {i for _,i in frames}
    def check(ok, matches, losses):
        record=panel_watch.compare((packets,counts,ids),.05,12.9,frames,shown)
        require(record["all_match"] is ok and record["missing"] == losses and
                record["browser_matches"] == matches and not record["screen_verified"],
                "missing or fabricated panel witness")
    check(True,4,0)
    ids.remove(1024)  # First presented frame was received just before the interval.
    check(False,3,1)
    ids.remove(1036)  # Received frame skipped by the browser still needs proof.
    check(False,3,2)
    ids.update((1024,1036))
    counts["internal_ok"] = False
    check(False,4,0)
    reject(panel_watch.compare,(packets,counts,ids),0,13,frames,shown)
    reject(panel_watch.compare,(packets,counts,ids),1,14.5,frames,shown)


if __name__=="__main__":
    test_wire()
    test_panel()
    print("PASS interior NIC, load, legacy counters, resets, UART coverage and missing display IDs")
