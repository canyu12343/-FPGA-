"""D6 03 qualification for the fine VGA servo. No video or depth estimation."""
import argparse
import binascii
import json
import re
import time
from pathlib import Path
if __package__:
    from .com9_verify_v7 import FMT, FIELDS
else:
    from com9_verify_v7 import FMT, FIELDS

MAGIC = b"\xaa\x55\xd6\x03"


def decode(data):
    if len(data) != FMT.size or data[:4] != MAGIC or data[4] != 58:
        raise ValueError("expected D6 03, length 58")
    if binascii.crc_hqx(data[:-2], 0xffff) != int.from_bytes(data[-2:], "little"):
        raise ValueError("crc")
    row = dict(zip(FIELDS, FMT.unpack(data)))
    del row["magic"]
    diag, status = row["diag"], row["status"]
    lines = row["line_l"] + row["line_r"]
    row.update(pair=bool(diag & 64), overflow=bool(diag & 128), retries=(diag >> 4) & 3,
               init_err_flags=diag & 15, locked=bool(status & 8), vts_failed=bool(status & 16),
               replay=bool(status & 128), dt_ms=row["dt_cyc"] / 27000,
               skew_lines=2 * row["dt_cyc"] / lines if lines else None)
    return row


def valid_phase(row):
    left, right = row["line_l"], row["line_r"]
    return (row["flags"] & 0x7f == 0x3b and row["status"] & 0x5c == 0x0c
            and not row["init_err_flags"] and min(left, right) >= 16
            and abs(left - right) <= 4
            and 32 * abs(row["dt_cyc"]) <= 7 * (left + right))


class Audit:
    """Only timed events count. A heartbeat, gap, or lost lock ends qualification."""
    def __init__(self):
        self.buf = bytearray()
        self.bad = self.pairs = self.beats = self.events = 0
        self.prev = None
        self.run = []
        self.signature = None
        self.frozen = None
        self.errors = set()
        self.last_done = None
        self.last_locked = None

    def feed(self, data):
        self.buf.extend(data)
        while len(self.buf) >= FMT.size:
            i = self.buf.find(MAGIC)
            if i < 0:
                del self.buf[:-3]
                break
            del self.buf[:i]
            if len(self.buf) < FMT.size:
                break
            try:
                row = decode(self.buf[:FMT.size])
            except ValueError:
                self.bad += 1
                del self.buf[0]
                continue
            del self.buf[:FMT.size]
            self._accept(row)
            yield row

    def _accept(self, r):
        if r["overflow"]:
            self.errors.add("tx_overflow")
        if r["vts_failed"]:
            self.errors.add("vts_fault")
        if r["init_err_flags"]:
            self.errors.add("sensor_init")
        if not (r["pair"] or r["replay"]):
            self.beats += 1
            if self.run:
                self.errors.add("pair_silence")
                self.run.clear()
            return
        if r["pair"]:
            self.pairs += 1
            if self.run:
                for key, mask in (("pair_id", 0xffffffff), ("cam1", 65535), ("cam2", 65535)):
                    if (r[key] - self.prev[key]) & mask != 1:
                        self.errors.add(key + "_gap")
                if r["stale"] != self.prev["stale"]:
                    self.errors.add("stale_pair")
            if valid_phase(r):
                self.run.append(abs(r["skew_lines"]))
                self.last_locked = r["pair_id"]
            elif self.run:
                self.errors.add("lost_lock")
                self.run.clear()
            self.prev = r
        if r["replay"]:
            if (not valid_phase(r) or r["flags"] != 0x3b or not r["status"] & 32
                    or r["capture"] == 0 or r["pixels"] != 19200 or r["issued"] != r["completed"]
                    or self.last_locked != r["pair_id"] or not self.run):
                self.errors.add("bad_replay")
            if self.last_done is not None and (r["completed"] - self.last_done) & 65535 != 1:
                self.errors.add("replay_sequence")
            self.last_done = r["completed"]
            tag = (r["capture"], r["frozen_pair"])
            signature = (r["left_crc"], r["right_crc"], r["depth_crc"])
            if self.signature is None:
                self.signature, self.frozen = signature, tag
            if tag != self.frozen or signature != self.signature:
                self.errors.add("frozen_change")
            self.events += 1

    def summary(self):
        seq = sorted(self.run)
        return dict(protocol="D603", pairs=self.pairs, consecutive_locked=len(seq),
                    p95_lines=seq[(95*len(seq)-1)//100] if seq else None,
                    peak_lines=max(seq, default=None), replays=self.events,
                    capture=self.frozen, crcs=self.signature, heartbeats=self.beats,
                    bad=self.bad, errors=sorted(self.errors),
                    passed=len(seq) >= 300 and self.events >= 15 and not self.bad and not self.errors)


def main():
    p = argparse.ArgumentParser()
    source = p.add_mutually_exclusive_group(required=True)
    source.add_argument("--read", type=Path, help="offline binary D603 stream")
    source.add_argument("--port", help="real COM port, e.g. COM9")
    p.add_argument("--seconds", type=float, default=60)
    p.add_argument("--out", type=Path, required=True, help="new result directory")
    a = p.parse_args()
    if not 1 <= a.seconds <= 3600:
        p.error("seconds must be 1..3600")
    if a.port and not re.fullmatch(r"COM[1-9]\d{0,2}", a.port, re.I):
        p.error("use a local COM port")
    a.out.mkdir(parents=True, exist_ok=False)
    audit = Audit()
    with (a.out/"packets.jsonl").open("x", encoding="utf8") as out:
        def consume(data):
            for row in audit.feed(data):
                print(json.dumps(row), file=out)
        if a.read:
            with a.read.open("rb") as raw:
                for data in iter(lambda: raw.read(4096), b""):
                    consume(data)
        else:
            if __package__:
                from .serial_win32 import Win32Serial
            else:
                from serial_win32 import Win32Serial
            with (a.out/"capture.bin").open("xb") as raw:
                dev = Win32Serial(a.port, 921600, timeout_ms=200)
                try:
                    end = time.monotonic() + a.seconds
                    while time.monotonic() < end and not audit.summary()["passed"]:
                        data = dev.read(4096)
                        raw.write(data)
                        consume(data)
                finally:
                    dev.close()
    result = dict(source="offline" if a.read else "serial", **audit.summary())
    (a.out/"summary.json").write_text(json.dumps(result, indent=2), encoding="utf8")
    print(json.dumps(result))
    return 0 if result["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
