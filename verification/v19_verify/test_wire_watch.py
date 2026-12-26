"""Wire/COM9 accounting oracles using only synthetic timestamps and counters."""
from copy import deepcopy
import binascii
import struct

from dev_roll import require
import panel_watch
import wire_watch
from selection import bench_failures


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


def test_illumination():
    def packet(seq, left, right, decision):
        head=struct.pack("<BBIIHHBB",0xa5,0x4d,seq,15680+(248<<20)+(3<<30),
                         left*192,right*192,0,0)+bytes([0,0,0,1,decision,0xc1])
        return head+struct.pack("<H",binascii.crc_hqx(head,0xffff))
    watch=panel_watch.Watch()
    one,two=packet(0xffffffff,1,2,0x95),packet(0,123,124,0x81)
    watch.bus.push(one[:4])
    watch.bus.push(one[4:]+two)
    assert watch.bus.c1==[0xffffffff,0]
    data=panel_watch.settings(watch.optics,watch.bus.c1)
    assert data["dark"]==data["dark_at_ceiling"]==1
    assert data["left_min_median_max"]==[1,62,123]
    assert data["right_min_median_max"]==[2,63,124]
    assert data["exposure_q4_min_max"]==[15680,15680] and data["gain_min_max"]==[248,248]
    watch.bus.push(two[:-1]+bytes([two[-1]^4]))
    assert watch.bus.cnt["bad_crc"]==1 and len(watch.optics)==2
    reject(panel_watch.settings,watch.optics,[0,0xffffffff])
    reject(panel_watch.settings,watch.optics,[0xffffffff])
    for col,value in enumerate([1,49000,-1,15681,249,256]):
        corrupt=deepcopy(watch.optics)
        corrupt[0][col]=value
        reject(panel_watch.settings,corrupt,watch.bus.c1)


def test_speeds():
    stats=dict(recoveries=0,rebinds=0,omitted=0)
    base=dict(panel=dict(missing=0,internal_ok=True,issues={},all_match=True),
              exposure_flow=dict(uart_all=True),min_300=True,stream_floor_count_10s=414,
              cloud=dict(empty=0),stages=dict(browser_cloud=dict(min_count=413)))
    assert not bench_failures(base,stats)
    base["panel"].update(issues=dict(dark_scan=51),internal_ok=False,all_match=False)
    base["stages"]["browser_cloud"]["min_count"]=32
    base["min_300"]=False
    two=bench_failures(base,stats)
    assert len(two)==2 and "扫描" in two[0] and "点云" in two[1]
    base["exposure_flow"]["uart_all"]=False
    base["stream_floor_count_10s"]=299
    assert len(bench_failures(base,dict(stats,omitted=1)))==5


if __name__=="__main__":
    test_wire()
    test_panel()
    test_illumination()
    test_speeds()
    print("PASS NIC, resets, UART coverage, CRC, light, mixed cloud and display failures")
