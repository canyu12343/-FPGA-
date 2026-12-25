"""Passive OSC9 camera, synchronisation and CCL telemetry.

Only CRC-checked A54D C1 records describe committed frames. C0 records
describe a transient device state and cannot certify either eye. A539 has
no checksum. The port is never written and no image data enters this file.
"""
import argparse
import binascii
import hashlib
import json
from collections import Counter
from pathlib import Path
import re
import statistics
import struct
import sys
import time

if __package__ and "." in __package__:
    from ..status_osc9_v9 import unpack as legacy
else:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    from status_osc9_v9 import unpack as legacy

MASK = 0xffffffff
CCL = ("label_overflow", "run_fifo", "equiv_fifo", "union_find")
METER = ("permit", "at_floor", "at_ceiling", "cooldown", "dark", "bright", "requested", "support")


def crc_ok(packet):
    return binascii.crc_hqx(packet[:22], 0xffff) == int.from_bytes(packet[22:24], "little")


def decode(packet):
    if len(packet) != 24 or packet[:2] != b"\xa5\x4d" or not crc_ok(packet):
        raise ValueError("bad camera record")
    fid, code = struct.unpack_from("<II", packet, 2)
    e, g = code & 0xfffff, (code >> 20) & 1023
    result = dict(pair=fid, exposure_q4=e, gain_code=g, exposure_lines=e / 16,
                  verified=bool(code >> 31), vts_lock=bool(code & (1 << 30)))
    if packet[21] == 0xc0:
        w = int.from_bytes(packet[10:21], "little")
        if w & 0xfffff:
            raise ValueError("reserved diagnostic bits")
        return dict(result, kind="waiting", vts_corrections=w >> 72, first_bad_addr=(w >> 56) & 65535,
                    expected=(w >> 48) & 255, actual=(w >> 40) & 255, first_bus=(w >> 38) & 3,
                    retries=(w >> 36) & 3, init_errors=(w >> 32) & 15, join_flags=(w >> 28) & 15,
                    control=(w >> 20) & 255)
    if packet[21] != 0xc1 or code >> 30 != 3 or not 16 <= e <= 15680 or not 16 <= g <= 248:
        raise ValueError("unsupported or unlocked frame")
    l, r, sat_l, sat_r = struct.unpack_from("<HHBB", packet, 10)
    fg = int.from_bytes(packet[16:19], "little")
    if max(l, r) > 255 * 192 or max(sat_l, sat_r) > 192 or (fg & 0xfffff) > 640*480:
        raise ValueError("impossible camera measurement")
    # Codes are floor(sum/1024) and floor(saturated_count/1024).
    return dict(result, kind="commit", y_l=l/192, y_r=r/192, saturated_l=sat_l/192,
                saturated_r=sat_r/192, fg_pixels=fg & 0xfffff, loc_errors=fg >> 20,
                changes=packet[19], decision=packet[20])


class Parser:
    def __init__(self):
        self.buf = bytearray()
        self.counters = Counter()

    def push(self, data):
        self.buf.extend(data)
        frame = []
        while len(self.buf) >= 2:
            if self.buf[0] != 165 or self.buf[1] not in (0x39, 0x3b, 0x4d):
                self.counters["discard"] += 1
                del self.buf[0]
                continue
            kind = self.buf[1]
            size = 20 if kind == 0x39 else 24
            if len(self.buf) < size:
                break
            raw = bytes(self.buf[:size])
            if size == 24 and not crc_ok(raw):
                self.counters["crc_error"] += 1
                del self.buf[0]
                continue
            try:
                if kind == 0x39:
                    row = dict(legacy(raw), kind="status")
                elif kind == 0x4d:
                    row = decode(raw)
                else:
                    self.counters["echo"] += 1
                    del self.buf[:size]
                    continue
            except ValueError:
                self.counters["malformed"] += 1
                del self.buf[0]
                continue
            self.counters[row["kind"]] += 1
            del self.buf[:size]
            frame.append(row)
        return frame


def gaps(records):
    jumps = Counter()
    for a,b in zip(records, records[1:]):
        d = (b["pair"]-a["pair"]) & MASK
        if d != 1:
            jumps["duplicate" if d == 0 else "reset_or_reorder" if d > MASK//2 else "skipped_ids"] += (
                d-1 if 1 < d <= MASK//2 else 1)
    return dict(jumps)


def describe(rows):
    status = [r for r in rows if r["kind"] == "status"]
    frames = [r for r in rows if r["kind"] == "commit"]
    waits = [r for r in rows if r["kind"] == "waiting"]
    r = dict(status_gaps=gaps(status), committed_gaps=gaps(frames),
             last_wait=waits[-1] if waits else None, status_end=status[-1] if status else None)
    if status:
        r.update({k:sum(bool(t[k]) for t in status) for k in
                  ("pipeline","link_gate","preview","hdmi_init","hdmi_error","init_errors")})
        r.update(max_abs_dt=max(abs(t["dt_cyc"]) for t in status),
                 max_abs_dline=max(abs(t["dline"]) for t in status))
    if not frames:
        return r
    r.update(first=frames[0], last=frames[-1], count=len(frames))
    r["flags"] = {n:sum((t["loc_errors"] >> i) & 1 for t in frames) for i,n in enumerate(CCL)}
    r["meter"] = {n:sum((t["decision"] >> i) & 1 for t in frames) for i,n in enumerate(METER)}
    r["medians"] = {k:statistics.median(t[k] for t in frames) for k in
                    ("exposure_lines","gain_code","y_l","y_r","saturated_l","saturated_r","fg_pixels")}
    r["settings"] = [dict(e_q4=e, gain=g, n=freq) for (e,g),freq in
                     Counter((t["exposure_q4"], t["gain_code"]) for t in frames).items()]
    return r


def parse(data):
    p=Parser()
    rows=p.push(data)
    return rows, dict(describe(rows), counters=dict(p.counters), partial=len(p.buf),
                      sha256=hashlib.sha256(data).hexdigest())


def acquire(port, seconds, out):
    if __package__ and "." in __package__:
        from ..serial_win32 import Win32Serial
    else:
        from serial_win32 import Win32Serial
    if not re.fullmatch(r"COM[1-9]\d{0,2}", port, re.I) or not 1 <= seconds <= 600:
        raise ValueError("select a local serial port and 1..600 seconds")
    out.mkdir(exist_ok=False, parents=True)
    handle = Win32Serial(port.upper(), 921600, timeout_ms=60)
    t = time.monotonic()
    try:
        with (out/"capture.bin").open("xb") as stream:
            while time.monotonic()-t < seconds:
                stream.write(handle.read(512))
        dt = time.monotonic()-t
    finally:
        handle.close()
    _, r = parse((out/"capture.bin").read_bytes())
    r.update(elapsed_s=dt, port=port.upper(), parser_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest())
    with (out/"summary.json").open("x",encoding="utf8") as f:
        json.dump(r, f, indent=2, sort_keys=True)
    return r


if __name__=="__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--port",required=True)
    cli.add_argument("--seconds",type=int,default=15)
    cli.add_argument("--out",type=Path,required=True)
    a=cli.parse_args()
    result = acquire(a.port,a.seconds,a.out)
    print(json.dumps(result, indent=2))
    c=result["counters"]
    sys.exit(0 if c.get("status") and c.get("commit") and not
             (c.get("malformed") or c.get("crc_error") or result["committed_gaps"].get("duplicate")) else 2)

