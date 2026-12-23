"""Independent camera IDs and internal scan checks with no device access."""
from copy import deepcopy
import struct
from raster_meter import Bus, link, summarize


def packet(raw):
    assert len(raw)==22
    return raw+link.crc(raw)


def capture(rate):
    bus=Bus()
    rows=[]
    # 16-bit display, 32-bit frame IDs and 16-bit nonces all wrap.
    for k in range(13):
        if k:
            for i in range(rate):
                fid=(0xffffff30+rate*(k-1)+i)&0xffffffff
                pair=struct.pack("<I",fid)
                cam=packet(b"\xa5\x4d"+pair+struct.pack("<I",0xc1000100)+bytes(11)+b"\xc1")
                reg=packet(b"\xa5\x4e"+pair+bytes(12)+b"\x63\x00\x60\xd1")
                raw=b"\xa5\x39"+bytes(18)+cam+reg
                for x in range(0,len(raw),9):bus.push(raw[x:x+9])
        ticket=(k+65530)&65535
        hdr=struct.pack("<2sBH",b"\xa5\x5f",0,ticket)
        b=struct.pack("<7BHBHBHH",16,96,0,23,204,129,90,(65510+5*k)&65535,
                      0,(65450+rate*k)&65535,0,(65118+60*k)&65535,(65118+60*k)&65535)
        bus.ticket=ticket
        bus.reply=None
        for octet in packet(hdr+b):bus.push(bytes([octet]))
        rows.append(dict(bus.reply,begin=k,end=k+.005))
    return rows,bus


def test_meter():
    for rate in (30,42):
        rows,bus=capture(rate)
        good=summarize(rows,bus,rate)
        assert good["internal_ok"] and not good["network_verified"] and not good["screen_verified"]
        assert good["deltas"]["published16"]==rate*12 and good["deltas"]["scans16"]==720
        assert good["common_commit_ids"]==rate*12 and good["preview_hz_host"]==rate
        assert not summarize(rows,bus,72-rate)["internal_ok"]
        for field in ("skipped8","published16","scan_errors_sat8","both_lit16","scans16",
                      "last_scan_phase","applied","configured","step","op","nonce","begin","end",
                      "i2c_error","controls","polls16","g25_high"):
            broken=deepcopy(rows)
            broken[4][field]+=13 if field not in ("nonce","configured","g25_high") else -1
            assert not summarize(broken,bus,rate)["internal_ok"],field
        for key in ("c1","d1"):
            bad=deepcopy(bus)
            getattr(bad,key).pop(7)
            assert not summarize(rows,bad,rate)["internal_ok"]
        bad=deepcopy(bus)
        bad.push(b"\xa5\x5f"+bytes(22))
        assert bad.cnt["bad_crc"] and not summarize(rows,bad,rate)["internal_ok"]
    print("PASS guarded 30/42 scan rates, camera IDs, CRC, publication, phase, loss and wraps")


if __name__=="__main__":test_meter()
