"""Audit the 50-exposure, 5-clock continuous pin model without field data."""
import argparse
from collections import Counter
import json
from pathlib import Path
import statistics
import zlib

from board19_pins import raw, sha, check, create, run_path, home, pins
import board19_stream as stream
import board19_packets as packets
from test_mac import np, wire


def bcd(n):
    check(0 <= n <= 99, "invalid two-digit count")
    return (n//10)*16+n%10


def rgb_crc(f, cert, rate):
    frame = dict(certificate=cert, **{name:f[name] for name in f.dtype.names})
    hud = packets.raster.render(frame)[0]
    if rate is not None:
        # Restrict the replacement to the two glyph cells. Location, range,
        # confidence, and sector content all come from this exact frame.
        pixels = packets.raster.reduce_pixels(frame)
        donor = packets.raster.overlay(pixels, None, None, rate, True)
        hud[16:48, 896:928] = donor[16:48, 896:928]
    rgb = packets.video.stamp_rgb(hud, frame)
    return zlib.crc32(rgb.astype("<u4", copy=False).view("u1").reshape(-1, 4)[:, 2::-1].tobytes())


def describe(cycles):
    values = sorted(t/27000 for t in cycles)
    return dict(min_ms=values[0], mean_ms=statistics.mean(values), max_ms=values[-1])


def throughput(sequence, period):
    delta = [b-a for a, b in zip(sequence, sequence[1:])]
    check(min(delta) > 0, "nonmonotone timestamps")
    return period*len(delta)/sum(delta)


def inspect(d):
    signature = stream.validate(d)
    root = stream.location(d)
    trace = packets.parse(raw(root/"trace.txt"))
    n = stream.COUNT
    check(n == 50 and set(trace) == {"PAIR", "FRAME", "TAIL", "SCREEN", "BANK", "TOTAL",
                                    "WAIT", "SLOT", "POST"}, "wrong continuous test")
    total, = trace["TOTAL"]
    wait, = trace["WAIT"]
    slot, = trace["SLOT"]
    post, = trace["POST"]
    check(total[:3] == [n, n*1600, n*1600*1110] and total[8:12] == [n, 3, n, 0]
          and total[13:] == [0, 0] and post == [0, 0, 0, 1, 0] and 0 < total[3] < 32
          and wait[1] < 7830 and slot[0] >= 1122 and sum(slot[2:]) == n*1600-1,
          "FIFO, camera or packet errors")
    pair = {r[0]:r for r in trace["PAIR"]}
    frames, tails = trace["FRAME"], trace["TAIL"]
    ids = list(range(4, 4+n))
    check([f[0] for f in frames] == ids and [t[0] for t in tails] == list(range(1, n+1))
          and all(pair[k][0:3] == [k]*3 and pair[k][8] for k in ids), "lost frame")
    captured = [pair[k][3] for k in ids]
    sent = [t[2] for t in tails]
    committed = [f[1] for f in frames]
    check(all(abs(b-a-pins.INTERVAL) < 1 for a,b in zip(captured, captured[1:]))
          and all(c < e < t for c, e, t in zip(captured, committed, sent, strict=True)), "time mismatch")
    scans, banks = trace["SCREEN"], trace["BANK"]
    check(len(scans) == len(banks) == total[12] and len(scans) > 60, "missing 1 s of live HDMI")

    # Every sequence number must identify the next physical observation.
    # These 5 scenes repeat; all retained wire bytes except the IDs and
    # certificate timing must repeat exactly. Independently reconstruct and
    # check both missing luma planes even when the input has repeated before.
    fixture = raw(home(d)/"0/packets.bin")
    reference = np.frombuffer(fixture, "u1").reshape(5, 1600, 1110)
    data = raw(root/"packets.bin")
    runs = np.frombuffer(data, "u1").reshape(n, 1600, 1110)
    optical, _ = packets.optical(d)
    ages, color = [], {}
    for i, rows in enumerate(runs):
        base = reference[i%5]
        check(np.array_equal(base[:, :54], rows[:, :54]) and np.array_equal(base[:, 58:82], rows[:, 58:82])
              and np.array_equal(base[:-1, 82:146], rows[:-1, 82:146])
              and np.array_equal(base[:, 146:-4], rows[:, 146:-4])
              and np.all(rows[:, 54:58] == np.frombuffer(ids[i].to_bytes(4, "big"), "u1")),
              "OSR1 header, XYZ, raw luma, Q6 or confidence changed")
        check(all(zlib.crc32(row[8:-4]) == int.from_bytes(row[-4:], "little") for row in rows),
              "incorrect MAC FCS")
        f = packets.unpack(rows, optical)
        h = wire.HEAD.unpack_from(rows[-1, 50:])
        check(h[9] == zlib.crc32(f.tobytes()), "reconstructed CRC failed")
        c = wire.certificate(rows[-1, 82:146], f, h[6], h[8])
        check(c["tick"] == captured[i] and c["alert_ms"] < 50 and
              abs(c["commit_ticks"]+captured[i]-committed[i]) < 4, "bad clock certificate")
        check(np.array_equal(base[-1, 120:142], rows[-1, 120:142]), "different status, box or XYZ")
        ages.append(c["alert_ticks"])
        if i < 5:
            for hz in (None, 42):
                color[(i, hz)] = rgb_crc(f, c, hz)

    active = []
    unique = []
    count = rate = 0
    for i, (scan, bank) in enumerate(zip(scans, banks, strict=True)):
        ack, shown, live_count, bcd_count, valid, value, live, t = bank
        check(t == banks[0][-1]+i*450000 and scan[0] == scans[0][0]+i and live,
              "wrong 60 Hz scan interval")
        completed = sum(v < t for v in committed)
        check(completed == shown and ack == shown % 2 and completed >= 1,
              "unacknowledged publication or wrong bank")
        if not unique or completed != unique[-1]:
            unique.append(completed)
            active.append(t)
            if i:
                count += 1
        if i and i % 60 == 0:
            rate, count = count, 0
        check(live_count == i % 60 and bcd_count == bcd(count) and valid == int(i >= 60)
              and value == bcd(rate) and rate in (0, 42), "HUD rate counts scans or reports early")
        check(scan[1] == color[((completed-1)%5, rate or None)], "full RGB checksum differs")
    check(unique == list(range(1, n+1)) and rate == 42, "lost update or absent live Hz readout")
    def elapsed(values):
        return describe([v-t for v,t in zip(values, captured, strict=True)])
    return dict(run=d.name, frames=n, tx_packets=total[1], scans=len(scans), pixels=n*640*480,
                hdmi_pixels=len(scans)*1280*720, distinct_updates=len(unique), display_hz=60,
                repeats=len(scans)-len(unique), first_complete_window=rate,
                camera_fps=throughput(captured, 27e6), commit_fps=throughput(committed, 27e6),
                tx_fps=throughput([t[1] for t in tails], 125e6),
                capture_to_alert=describe(ages), capture_to_commit=elapsed(committed),
                capture_to_mac_tail=elapsed(sent), capture_to_first_scan_start=elapsed(active),
                queue_peak=total[3], raw_peak=total[6], camera_line_peak=max(total[4:6]),
                max_ticket=wait[1], slots=slot, post=post, new_bank_intervals_ticks=dict(Counter(
                    b-a for a,b in zip(active, active[1:]))), source=sha(raw(root/"trial.json")),
                trace=signature, wire=sha(data), fixture=sha(fixture), script=sha(raw(Path(__file__))),
                hardware=False, simulated=True)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("run")
    ap.add_argument("--seal", action="store_true")
    args = ap.parse_args()
    target = run_path(args.run)
    report = inspect(target)
    body = json.dumps(report, sort_keys=True, indent=2).encode("ascii")
    result = stream.location(target)/"continuous.json"
    if args.seal:
        create(result, body)
    check(raw(result) == body, "continuous evidence changed")
    print(body.decode("ascii"))
