"""Passive OSC9 serial diagnostics. A5 39 has no CRC or bitstream ID.

Never sends markers, consumes video, or certifies physical status. D603 and
OSV8 are different protocols. Only the live CLI opens a port, on request.
"""
import argparse
import binascii
from collections import Counter
import hashlib
import json
from pathlib import Path
import re
import struct
import time

REPORT = struct.Struct("<2sBBIihHI")
MASK = (1 << 32) - 1
FLAGS = {"link_gate": 7, "hdmi_error": 6, "hdmi_init": 5, "preview": 4, "pipeline": 3}
INIT = ("cam1_nack", "cam2_nack", "sccb_timeout", "register_readback")
LAMPS = {0: "uncalibrated", 1: "green", 2: "yellow", 4: "red", 6: "unknown"}


def unpack(data):
    code, led, err, pair, dt, lines, stale, lost = REPORT.unpack(data)
    # The pairer accepts at most 450000 ticks. Its measured HREF period is
    # in [16,65535], and the signed quotient is rounded to nearest.
    if (code != b"\xa5\x39" or err > 15 or (led & 7) not in LAMPS
            or led & 0x60 == 0x60 or (led & 8 and (err or abs(lines) > 1))
            or abs(dt) > 450000 or lines * dt < 0
            or not (abs(dt)+32767)//65535 <= abs(lines) <= (abs(dt)+8)//16):
        raise ValueError("invalid OSC9 status")
    return dict(pair=pair, dt_cyc=dt, dt_ms=round(dt/27000, 6), dline=lines,
                stale16=stale, lost32=lost, led=led, lamps=LAMPS[led & 7],
                init_errors=[name for i, name in enumerate(INIT) if err & (1 << i)],
                **{name: bool(led & (1 << bit)) for name, bit in FLAGS.items()})


class Monitor:
    def __init__(self):
        self.buf = bytearray()
        self.last = self.when = None
        self.counts = Counter()
        self.run = self.best = self.max_lines = self.max_ticks = 0

    def discard(self, n):
        if n:
            self.counts["discarded_bytes"] += n
            del self.buf[:n]
            self.run = 0

    def feed(self, data, now):
        self.buf.extend(data)
        while self.buf:
            i = self.buf.find(b"\xa5")
            self.discard(i if i >= 0 else len(self.buf))
            if len(self.buf) < 2:
                return
            if self.buf[1] == 0x3b:
                # A trailing time witness from a previous client may arrive.
                if len(self.buf) < 24:
                    return
                if binascii.crc_hqx(self.buf[:22], 0xffff) == int.from_bytes(self.buf[22:24], "little"):
                    self.counts["witness_replies"] += 1
                    del self.buf[:24]
                    continue
                self.counts["bad_reply_crc"] += 1
                self.discard(1)
                continue
            if self.buf[1] != 0x39:
                self.discard(1)
                continue
            if len(self.buf) < REPORT.size:
                return
            try:
                row = unpack(self.buf[:REPORT.size])
            except ValueError:
                self.counts["malformed"] += 1
                self.discard(1)
                continue
            del self.buf[:REPORT.size]
            self.counts["reports"] += 1
            self.max_lines = max(self.max_lines, abs(row["dline"]))
            self.max_ticks = max(self.max_ticks, abs(row["dt_cyc"]))
            for flag in FLAGS:
                self.counts[flag + "_reports"] += int(row[flag])
            self.counts.update(row["init_errors"])
            if self.last is not None:
                if ((row["pair"] - self.last["pair"]) & MASK) != 1:
                    self.counts["sequence_breaks"] += 1
                    self.run = 0
                if not 0 <= now - self.when <= .30:
                    self.counts["host_time_gaps"] += 1
                    self.run = 0
                # The counters are truncated or resettable. Record observed
                # transitions, not an invented number of lost UDP packets.
                for key in ("stale16", "lost32", "link_gate", "preview", "pipeline"):
                    if row[key] != self.last[key]:
                        self.counts[key + "_changes"] += 1
            self.run += 1
            self.best = max(self.best, self.run)
            self.last, self.when = row, now

    def summary(self, now):
        age = now - self.when if self.when is not None else None
        current = self.last if self.run >= 3 and 0 <= age <= .30 else None
        notes = []
        if current is None:
            notes.append("没有新鲜、连续的三条 A5 39。检查镜像、串口占用、波特率和两眼配对。")
        else:
            if current["init_errors"]:
                notes.append("相机初始化异常，先查 " + ", ".join(current["init_errors"]))
            if not current["pipeline"]:
                notes.append("同步或深度通路未就绪。用 D603 单独检查行偏、锁定与读回。")
            if current["hdmi_error"] or not current["hdmi_init"]:
                notes.append("MS7210 未完成配置。检查共用复位和 HDMI 控制总线。")
            if not current["preview"]:
                notes.append("预览状态未置位。检查视频更新、溢出或曾经跳帧，可用按键色条隔离显示通路。")
            if not current["link_gate"]:
                notes.append("网口未放行。只看 HDMI 时可不接网线。需要 UDP 时检查网卡协商、线缆和 PHY。")
        if self.counts["lost32_changes"] or self.counts["stale16_changes"]:
            notes.append("采集丢弃或过期计数有变化。请查原始记录，不能据此推断 UDP 丢包量。")
        return dict(protocol="OSC9_A539", diagnostic_only=True, has_crc=False,
                    image_readback=False, field_verified=False, transport_verified=False,
                    current=current, last_observed=self.last, host_age_s=age, notes=notes,
                    consecutive=self.run, longest=self.best, trailing_bytes=len(self.buf),
                    max_abs_dline=self.max_lines, max_abs_dt_cyc=self.max_ticks, counts=dict(self.counts))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--port", required=True)
    p.add_argument("--seconds", type=int, default=15)
    p.add_argument("--out", type=Path, required=True)
    a = p.parse_args()
    if not re.fullmatch(r"COM[1-9]\d{0,2}", a.port, re.I) or not 1 <= a.seconds <= 120:
        p.error("select a local COM port and 1..120 seconds")
    if __package__:
        from .serial_win32 import Win32Serial
    else:
        from serial_win32 import Win32Serial
    a.out.mkdir(parents=True, exist_ok=False)
    state, digest = Monitor(), hashlib.sha256()
    port = Win32Serial(a.port.upper(), 921600, timeout_ms=60)
    start = time.monotonic()
    try:
        with (a.out / "capture.bin").open("xb") as raw:
            while time.monotonic() - start < a.seconds:
                chunk = port.read(512)
                raw.write(chunk)
                digest.update(chunk)
                state.feed(chunk, time.monotonic())
        end = time.monotonic()
    finally:
        port.close()
    result = dict(state.summary(end), port=a.port.upper(), elapsed_s=end-start,
                  raw_sha256=digest.hexdigest())
    text = json.dumps(result, ensure_ascii=False, indent=2)
    (a.out / "summary.json").write_text(text, encoding="utf8")
    print(text)
    return 0 if result["current"] is not None else 2


if __name__ == "__main__":
    raise SystemExit(main())
