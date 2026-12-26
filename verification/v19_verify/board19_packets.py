"""Compare all OSR1 output bytes, reconstructed luma, certificates and HDMI.

Inputs are the asynchronous artificial DVP tests. Never open an image group
or a network interface. The immutable Swift wire files are an independent
pre-transport baseline. They are NOT used to synthesize missing rectified
data. The only source of such pixels is the OSR1 raw eyes and the staged ROM.
"""
import argparse
import json
from pathlib import Path
import re
import zlib

import board19_pins as dvp
from board19_pins import home, raw, sha, check, create, run_path
from stage_osr import compact, CORE, checksum
from test_mac import reference, wire, np
from physical_profile_v10 import cp
from hallway_replay import indices, linear
import detail_scan as video
import panel_wire_scan as raster


PARENT = dvp.profile.PARENT
V16 = PARENT.parent/"guard42_20261223_190630_523766_s1"
SWIFT = PARENT.parent/"swift_20261223_160012_087891_s1"
LAYOUT = "d52ba94577226df337d07034cf5bfc739b5cd5d362421c53404687b714c9e9d8"
RASTER = "b6542711df175f872bd64f021759c5d8f92d9e44d9c74140e5a712408e068730"
DATA = "fbff7547e5fde5c1c44f597d54c70ce7197fac98d6fa7c6d942a4912cd789b84"
COUNT = 1600
N = 640*480
LENGTH = 1110
FORMAT = np.dtype([("raw_left", "u1"), ("raw_right", "u1"), ("disp_q", "<u2"), ("conf", "u1")])


def pinned(path, digest):
    data = raw(path)
    check(sha(data) == digest, "unverified input "+path.name)
    return data


def original():
    parent = json.loads(pinned(V16/"assembly.json", LAYOUT))
    scan = json.loads(pinned(PARENT/"detail_scan.json", RASTER))
    record = json.loads(pinned(SWIFT/"pin_trial/summary.json", DATA))
    check(parent["display_parent"] == SWIFT.name and scan["packet_trial"] == DATA and
          scan["assembly"] == sha(raw(PARENT/"assembly.json")) and not record["physical"] and
          [t["index"] for t in record["tests"]] == list(range(8)), "unexpected synthetic reference")
    return record["tests"]


def optical(d):
    boot = bytes.fromhex(raw(d/"src/grid_boot.hex").decode("ascii"))
    grid = b"".join(boot[k*1034+8:min(k*1034+1032, len(boot)-2)] for k in range(10))
    check(len(grid) == 41*31*8 and boot == b"".join(cp.grid_datagrams(grid, 99)),
          "wrong calibration epoch, layout or CRC")
    board = raw(d/"src"/CORE).decode("ascii")
    coeff = tuple(int(x) for x in re.findall(r"(?:22|32)'d(\d+)", board))
    check(len(coeff) == 4, "incomplete XYZ constants")
    return indices(grid), coeff


def parse(blob):
    result = {}
    for line in blob.decode("ascii").splitlines():
        op, *data = line.split()
        result.setdefault(op, []).append(list(map(int, data)))
    return result


def trace(index, expected, before, after, refusal=None):
    a, b = parse(before), parse(after)
    check(a.keys() == b.keys() and all(a[k] == b[k] for k in a if k not in ("SCREEN", "SLOT", "TOTAL")),
          "capture, wait, alert, commit or error handling changed")
    old, = a["TOTAL"]
    totals, = b["TOTAL"]
    slots, = b["SLOT"]
    check(totals[:2] == old[:2] and totals[4:] == old[4:] and totals[1] == expected["total"]
          and totals[2] == LENGTH*totals[1] and 0 < totals[3] <= old[3] < 32
          and len(slots) == 4 and LENGTH+12 <= slots[0] <= slots[1]
          and slots[2]+slots[3] == totals[1]-1, "FIFO or IFG")
    check(expected["accepted"] == [row[0] for row in b["FRAME"]] and len(b["FRAME"]) == totals[0]
          and len(b.get("ABORT", [])) == int(index >= 2) and b["WAIT"][0][1] < 7830,
          "missing frame or bad short-line rejection")
    screen = b["SCREEN"]
    check(len(screen) == totals[12] and [r[::2] for r in screen] == [r[::2] for r in a["SCREEN"]]
          and all(v[0] == u[0]+1 for u, v in zip(screen, screen[1:])), "skipped display scans")
    pair = {p[0]: p for p in b["PAIR"]}
    clocks = [pair[k+1][3]-pair[k][3] for k in range(1, len(pair))]
    check(all(abs(t-dvp.pins.INTERVAL) < 1 for t in clocks)
          and all(pair[k][8] for k in expected["accepted"]), "capture rate or lock")
    if index == 4:
        check(b["VTS"] == [[1, 1, 985], [2, 1, 984]] and b["ACK"] == [[2, 1, 0], [3, 2, 0]]
              and b["APPLY"] == [[2, 985, 1896], [3, 984, 0]] and pair[1][5] == 473
              and pair[9][5] == -180 and b"ERROR 8192 1 1 1" in refusal
              and b"transport or camera state" in refusal and b"FRAME " not in refusal,
              "unrecovered sensor skew or missing negative test")
    return b, pair, dict(accepted=expected["accepted"], packets=totals[1], interrupted=expected["prefix"],
                         queue=totals[3], prior_queue=old[3], slots=slots, wait=b["WAIT"][0],
                         scans=len(screen), intervals=clocks)


def wire_bytes(old, new, n):
    check(len(old) == n*1494 and len(new) == n*LENGTH, "wrong MAC byte count")
    a = np.frombuffer(old, "u1").reshape(n, 1494)
    b = np.frombuffer(new, "u1").reshape(n, LENGTH)
    prefix = compact(old[:50])
    check(not checksum(prefix[22:42]) and np.all(a[:, :50] == a[0, :50])
          and np.all(b[:, :50] == np.frombuffer(prefix, "u1")), "endpoint, lengths or IP checksum")
    check(np.all(a[:, 50:54] == np.frombuffer(b"OSC9", "u1"))
          and np.all(b[:, 50:54] == np.frombuffer(b"OSR1", "u1"))
          and np.array_equal(a[:, 54:80], b[:, 54:80]) and np.all(a[:, 80:82] == (7, 2))
          and np.all(b[:, 80:82] == (5, 3)) and np.array_equal(a[:, 82:146], b[:, 82:146]),
          "metadata, XYZ or terminal mismatch")
    original = a[:, 146:-4].reshape(-1, 7)
    actual = b[:, 146:-4].reshape(-1, 5)
    check(np.array_equal(original[:, :2], actual[:, :2]) and
          np.array_equal(original[:, 4:], actual[:, 2:]), "raw eye, Q6 or confidence mismatch")
    check(all(zlib.crc32(row[8:-4]) == int.from_bytes(row[-4:], "little") for row in b),
          "bad Ethernet FCS")
    return a, b


def unpack(source, maps):
    encoded = np.frombuffer(source[:, 146:-4].tobytes(), FORMAT).reshape(480, 640)
    frame = np.empty((480, 640), wire.DTYPE)
    for name in FORMAT.names:
        frame[name] = encoded[name]
    for side, (valid, taps) in zip(("left", "right"), maps, strict=True):
        frame[side] = np.where(valid, linear(frame["raw_"+side], *taps), 0)
    return frame


def screen_crc(pixels, cert):
    f = dict(certificate=cert, **{k: pixels[k] for k in pixels.dtype.names})
    rgb = video.stamp_rgb(raster.render(f)[0], f)
    check(rgb.shape == (720, 1280), "wrong raster")
    return zlib.crc32(rgb.astype("<u4", copy=False).view("u1").reshape(-1, 4)[:, 2::-1].tobytes())


def inspect(d, index, test, optics):
    target = home(d)/str(index)
    original_path = SWIFT/"sync_entry" if index == 4 else SWIFT/"pin_trial"/str(index)
    prior = pinned(original_path/"trace.txt", test["trace"])
    current = raw(target/"trace.txt")
    negative = None
    if index == 4:
        refused = home(d)/"refusal"
        negative = raw(refused/"trace.txt")
        check(not raw(refused/"packets.bin"), "published out of lock")
    events, pair, report = trace(index, test, prior, current, negative)
    prior_wire = pinned(original_path/"packets.bin", test["frames"])
    wire_data = raw(target/"packets.bin")
    a, b = wire_bytes(prior_wire, wire_data, report["packets"])
    maps, coeff = optics
    ids = []
    frame_crcs, video_crcs, ages, delays = [], [], [], []
    offset = 0
    start = test["accepted"][0]
    for seq in range(start, start+5):
        whole = seq in test["accepted"]
        count = COUNT if whole else report["interrupted"]
        rows = b[offset:offset+count]
        check(all(wire.HEAD.unpack_from(x)[1:6] == (seq, j, COUNT, 640, 480)
                  for j, x in enumerate(rows[:, 50:])), "incorrect wire order")
        if whole:
            pixels = unpack(rows, maps)
            blob = pixels.tobytes()
            check(a[offset:offset+count, 146:-4].tobytes() == blob, "two rectified eyes not bit-exact")
            header = wire.HEAD.unpack_from(rows[-1, 50:])
            check(header[7] == 99 and header[9] == zlib.crc32(blob) and header[10] & 1
                  and header[11:] == (6, 5, 3), "terminal CRC or fixed-point contract")
            cert = wire.certificate(rows[-1, 82:146], pixels, header[6], header[8])
            check(cert["tick"] == pair[seq][3] and cert["alert_ms"] <= 50
                  and cert["commit_ticks"] <= dvp.pins.INTERVAL+7830, "timestamp deadline")
            points = reference(pixels["disp_q"], pixels["conf"], coeff)
            check(rows[:-1, 82:146].tobytes() == points.tobytes(), "changed XYZ")
            ids.append(seq)
            frame_crcs.append(header[9])
            video_crcs.append(screen_crc(pixels, cert))
            ages.append(cert["alert_ticks"])
            delays.append(cert["commit_ticks"])
        else:
            check(not count or not np.any(rows[:, 78] & 1), "partial frame publication")
        offset += count
    # Preserve repetition of raster scans. Different commits per HDMI scan
    # would otherwise be masked by comparing a set of unique checksums.
    which = {crc: i for i, crc in enumerate(test["scan_crcs"])}
    expected = [video_crcs[which[x[1]]] for x in parse(prior)["SCREEN"]]
    check(len(which) == len(ids) and expected == [x[1] for x in events["SCREEN"]],
          "a displayed raster differs from the independent V17 RGB reference")
    check(ids == test["accepted"] and offset == len(b) and ages == test["alert_ticks"],
          "unaccounted packet or different board alert")
    report.update(index=index, frame_crc=frame_crcs, video_crc=video_crcs,
                  alert_cycles=ages, commit_cycles=delays, trace=sha(current), frames=sha(wire_data))
    if negative:
        report["refusal"] = sha(negative)
    return report


def proof(d):
    binaries = dvp.verify_model(d)
    data = original()
    optics = optical(d)
    tests = [inspect(d, k, data[k], optics) for k in range(8)]
    good = sum(len(t["accepted"]) for t in tests)
    scans = sum(t["scans"] for t in tests)
    check(good == 34 and binaries == dvp.verify_model(d), "incomplete model or changed inputs")
    return dict(tests=tests, complete=good, bad_lines=6, scans=scans, video_pixels=scans*1280*720,
                camera_pixels=good*N, packets=sum(t["packets"] for t in tests), modeled_sccb=True,
                clock_hz=float(dvp.pins.RATE), synthetic=True, hardware=False,
                source=sha(raw(d/"assembly.json")), model=binaries, parent=DATA,
                trial=sha(raw(home(d)/"trial.json")), script=sha(raw(Path(__file__))))


def verify(d, seal=False):
    data = proof(d)
    f = home(d)/"packets.json"
    if seal:
        create(f, json.dumps(data, sort_keys=True, indent=2).encode("ascii"))
    check(json.loads(raw(f)) == data, "packet evidence drift")
    return data, sha(raw(f))


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("run")
    act = ap.add_mutually_exclusive_group()
    act.add_argument("--case", type=int, choices=range(8))
    act.add_argument("--seal", action="store_true")
    args = ap.parse_args()
    dest = run_path(args.run)
    if args.case is not None:
        dvp.verify_model(dest)
        print(inspect(dest, args.case, original()[args.case], optical(dest)))
    else:
        info, digest = verify(dest, args.seal)
        print("PASS", info["complete"], "complete,", info["scans"], "raster scans,", info["packets"],
              "packets", digest)
