"""Wire/COM9 accounting oracles using only synthetic timestamps and counters."""
from copy import deepcopy
import binascii
import struct
import sys
from types import SimpleNamespace
from unittest.mock import patch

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


def windows_error(code):
    error = OSError("private error text")
    error.winerror = code
    return error


def test_identity_binding():
    # Exercise both Win32 output buffers without loading a DLL or looking up a NIC.
    import ctypes as ct
    def resolve(name, token):
        assert name == "private alias"
        ct.cast(token, ct.POINTER(ct.c_uint64))[0] = (1 << 55) + 7
        return 0

    def identify(token, stable):
        assert ct.cast(token, ct.POINTER(ct.c_uint64))[0] == (1 << 55) + 7
        ct.cast(stable, ct.POINTER(ct.c_ubyte))[15] = 9
        return 0

    api = SimpleNamespace(ConvertInterfaceAliasToLuid=resolve, ConvertInterfaceLuidToGuid=identify)
    with patch.object(ct, "WinDLL", create=True, return_value=api), \
            patch.object(wire_watch, "os", SimpleNamespace(name="nt")):
        reader = wire_watch._identity_reader.__wrapped__()
        assert reader("private alias") == ((1 << 55) + 7, bytes(15) + b"\x09")


def simulate(script, *, stage=None, change=0, busy=False, body=None, env=True):
    """Run the actual watch loop inline, with no threads, devices or I/O."""
    alias = "private adapter"
    selection = {"PG200_ADAPTER":alias} if env else {}
    state = SimpleNamespace(now=0., calls=0, identities=0, stopped=False)

    def identify(name):
        assert name == alias
        state.identities += 1
        if stage == "identity":
            raise windows_error(122)
        return ("private identity", state.identities == change)

    def cards(*, pernic, nowrap):
        assert pernic is True and nowrap is False
        step = script[state.calls]
        state.calls += 1
        delay, value = step if isinstance(step, tuple) else (.01, step)
        state.now += delay
        if isinstance(value, BaseException):
            raise value
        if value is None:
            return {}
        if stage == "switch":
            selection["PG200_ADAPTER"] = "another adapter"
        return {alias:SimpleNamespace(bytes_recv=value*100, packets_recv=value,
                                      dropin=value, errin=value)}

    def cpu(interval):
        assert interval is None
        if stage == "cpu":
            raise windows_error(111)
        return 20.

    def memory():
        if stage == "memory":
            raise windows_error(234)
        return SimpleNamespace(available=1048576)

    def wait(period):
        assert period == .25
        state.now += period
        state.stopped = state.calls == len(script)

    def thread(*, target, **kwargs):
        return SimpleNamespace(start=target, join=lambda timeout:None, is_alive=lambda:busy)

    watch = wire_watch.Watch(identify=identify)
    watch.stop = SimpleNamespace(wait=wait, is_set=lambda:state.stopped,
                                 set=lambda:setattr(state,"stopped",True))
    fake = SimpleNamespace(net_io_counters=cards, cpu_percent=cpu, virtual_memory=memory)
    def unexpected_io(*args):
        raise AssertionError("unexpected receipt I/O")

    with patch.dict(sys.modules, {"psutil":fake}), patch.multiple(wire_watch,
            os=SimpleNamespace(environ=selection), time=SimpleNamespace(perf_counter=lambda:state.now),
            Thread=thread, sha=unexpected_io, read=unexpected_io, save=unexpected_io):
        try:
            with watch:
                if body:
                    raise body
        except ValueError as exc:
            assert watch.failed and not watch.checked and body is None
            assert "private" not in str(exc) and "sample=" in str(exc) and "stage=" in str(exc)
            assert "private" not in repr((watch.failure, watch.retries))
            reject(watch.seal, "station", "browser")
        else:
            assert watch.checked and not watch.failed and watch.failure is None
    return watch, state.calls


def test_retries():
    for code in (111,122,234):
        w, calls = simulate([1, windows_error(code), 4, 6])
        assert not w.failed and calls == 4 and [s[3] for s in w.samples] == [1,4,6]
        assert w.retries == [dict(sample=2, stage="enumeration", error="OSError", winerror=code)]
        r = wire_watch.inside(w.samples, 0., 1., [])
        assert r["intervals"] == 2 and r["packets_received"] == 5 and r["max_sample_ms"] == 20.
        # A boundary inside the first attempt must exclude the entire snapshot.
        reject(wire_watch.inside, w.samples, .265, 1., [])
    w, calls = simulate([windows_error(111),1,2,windows_error(122),3])
    assert calls == 5 and len(w.samples) == 3
    with patch.multiple(wire_watch, sha=lambda path:"hash", save=lambda stem,record:record):
        doc = w.seal("station","browser","cpu")
        assert doc["retry_count"] == 2 and [e["sample"] for e in doc["retries"]] == [1,3]
        assert "private" not in repr(doc) and doc["processors"] == "cpu"
        with patch.object(wire_watch, "read", lambda name:doc):
            args = "receipt", "station", "browser"
            assert wire_watch.load(*args) == w.samples
            doc["retries"].reverse()
            reject(wire_watch.load,*args)
            doc["retries"].reverse()
            doc["samples"][0][1] = .25
            reject(wire_watch.load,*args)
            doc.pop("retries")
            reject(wire_watch.load,*args)
            doc.pop("retry_count")
            assert wire_watch.load(*args) == w.samples  # Legacy receipt.


def test_failures():
    retry = windows_error(122)
    def check(script, why, n, **kwargs):
        w, calls = simulate(script, **kwargs)
        assert w.failed and w.failure["stage"] == why and calls == n, (w.failure, calls)
        assert w.failure["sample"] == len(w.samples)+1
        return w
    check([1,2,3], "configuration", 0, env=False)
    check([1,2], "insufficient_samples", 2)
    check([1,2,3], "join_timeout", 3, busy=True)
    check([1,2,3], "identity", 0, stage="identity")
    check([1,2,3], "identity_changed", 1, change=2)
    check([1,2,3], "selection_changed", 1, stage="switch")
    check([1,2,3], "cpu", 1, stage="cpu")
    check([1,2,3], "memory", 1, stage="memory")
    check([1,2,3,None,4], "adapter_missing", 4)
    check([1,2,3,1,4], "counter_reset", 4)
    check([1,2,3,retry,0,4], "counter_reset", 5)
    check([1,2,3,retry,None,4], "adapter_missing", 5)
    check([1,2,3,retry,4], "identity_changed", 4, change=8)
    check([1,2,3,(.25,retry),4], "retry_expired", 4)
    check([1,2,3,retry,(.26,4)], "retry_overrun", 5)
    w = check([1,2,3,retry,windows_error(111),4], "enumeration", 5)
    assert len(w.samples) == 3 and len(w.retries) == 1
    assert w.failure["winerror"] == 111 and w.failure["first_winerror"] == 122
    for exc in (OSError(122,"private text"), windows_error(5), KeyError("private adapter"),
                ValueError("private text"), RuntimeError("private text")):
        w = check([1,2,3,exc,4], "enumeration", 4)
        assert not w.retries and w.failure["error"] == type(exc).__name__
    original = RuntimeError("body failed")
    try:
        simulate([None], body=original)
    except RuntimeError as exc:
        assert exc is original
        if hasattr(exc, "add_note"):
            assert "adapter_missing" in exc.__notes__[0] and "private" not in exc.__notes__[0]
    else:
        raise AssertionError("primary exception suppressed")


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
    test_identity_binding()
    test_retries()
    test_failures()
    test_panel()
    test_illumination()
    test_speeds()
    print("PASS NIC retries, identity, deadlines, resets, privacy, UART coverage, CRC, light, mixed cloud and display failures")
