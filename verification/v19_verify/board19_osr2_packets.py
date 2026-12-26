"""OSR2 whole-pipeline proof against independently frozen E99 byte streams."""
import argparse
import json
from pathlib import Path
import zlib

import board19_osr2_pins as dvp
import board19_packets as old
from board19_osr2_pins import home, run_path, raw, check, create, sha
from board19_pacing import burst
from stage_osr import compact
from stage_osr2 import prefix
from test_mac import np, reference, wire


def macro(index, records, current, prior, negative):
    a, b = old.parse(prior), old.parse(current)
    mac = [r[0] for r in b.pop("MAC")]
    check(set(a) == set(b) and all(a[k] == b[k] for k in a if k not in ("SCREEN","TOTAL","SLOT")),
          "capture, cancellation, timing, skew or commit changed")
    total, = b["TOTAL"]
    baseline, = a["TOTAL"]
    slots, = b["SLOT"]
    check(total[0] == baseline[0] and total[4:] == baseline[4:] and 0 < total[3] < 32
          and total[2] == total[1]*1366 and len(mac) == total[1] and b["WAIT"][0][1] < 7830,
          "packet count or occupancy")
    gaps = [v-u for u,v in zip(mac,mac[1:])]
    early = sum(g < 2160 for g in gaps)
    check(slots == [min(gaps), max(gaps), early, len(gaps)-early] and min(gaps) >= 1378,
          "short IFG or inconsistent slot log")
    check([v[0] for v in b["FRAME"]] == records["accepted"] and len(b["FRAME"]) == total[0]
          and len(b.get("ABORT",[])) == int(index >= 2), "unexpected frame count")
    check([v[::2] for v in a["SCREEN"]] == [v[::2] for v in b["SCREEN"]]
          and len(b["SCREEN"]) == total[12], "lost HDMI scan")
    if index == 4:
        check(b["ACK"] == [[2,1,0],[3,2,0]] and b["VTS"] == [[1,1,985],[2,1,984]]
              and b["APPLY"] == [[2,985,1896],[3,984,0]] and b"ERROR 8192 1 1 1" in negative
              and b"transport or camera state" in negative and b"FRAME " not in negative,
              "absent out-of-lock refusal")
    partial = total[1]-1280*total[0]
    check(0 <= partial < 1280 and abs(partial*240-records["prefix"]*192) < 240
          and (index >= 2 or not partial), "unexplained partial packet")
    diag = dict(index=index, accepted=records["accepted"], interrupted=partial, packets=total[1],
                slots=slots, peak=total[3], prior_peak=baseline[3], scans=len(b["SCREEN"]),
                peak_100us=burst(mac, 100000), peak_1ms=burst(mac, 1000000), wait=b["WAIT"][0],
                emergency=early)
    if index == 4:
        diag.update(refusal=sha(negative))
    return a, b, diag


def restore(rows, maps):
    f = np.frombuffer(rows[:, 162:-4].tobytes(), old.FORMAT).reshape(480, 640)
    observed = np.empty((480,640), wire.DTYPE)
    for name in old.FORMAT.names:
        observed[name] = f[name]
    for name, (ok, coords) in zip(("left","right"), maps, strict=True):
        observed[name] = np.where(ok, old.linear(f["raw_"+name], *coords), 0)
    return observed


def inspect(d, index, data, maps, coeff, control):
    folder = home(d)/str(index)
    src = old.SWIFT/"sync_entry" if index == 4 else old.SWIFT/"pin_trial"/str(index)
    prior = old.pinned(src/"trace.txt", data["trace"])
    actual = raw(folder/"trace.txt")
    neg = None
    if index == 4:
        neg = raw(home(d)/"refusal/trace.txt")
        check(not raw(home(d)/"refusal/packets.bin"), "out of lock transport")
    baseline, events, row = macro(index, data, actual, prior, neg)
    expected = old.pinned(src/"packets.bin", data["frames"])
    generated = raw(folder/"packets.bin")
    a = np.frombuffer(expected, "u1").reshape(data["total"], 1494)
    b = np.frombuffer(generated, "u1").reshape(row["packets"], 1366)
    bound = np.frombuffer(prefix(compact(expected[:50])), "u1")
    check(np.all(b[:, :50] == bound) and np.all(b[:,50:54] == np.frombuffer(b"OSR2", "u1"))
          and np.all(b[:,80:82] == (5,4)) and np.all(b[:,60:62] == (5,0)),
          "OSR2 framing, endpoint or IP checksum")
    check(all(zlib.crc32(v[8:-4]) == int.from_bytes(v[-4:], "little") for v in b), "OSR2 FCS")
    pair = {v[0]:v for v in events["PAIR"]}
    camera, display, alerts, commit = [], [], [], []
    first = row["accepted"][0]
    old_at = new_at = 0
    for f in range(5):
        seq = first+f
        full = seq in row["accepted"]
        count = 1280 if full else row["interrupted"]
        length = 1600 if full else data["prefix"]
        before = a[old_at:old_at+length] if full else control[f]
        rows = b[new_at:new_at+count]
        old_at += length
        new_at += count
        if not count:
            continue
        check(np.all(rows[:,54:58] == np.frombuffer(seq.to_bytes(4,"big"), "u1"))
              and rows[:,58:60].tobytes() == np.arange(count, dtype=">u2").tobytes()
              and np.all(rows[:,62:74] == (before[0,62:74] if full else a[0,62:74]))
              and np.all(rows[:,79] == 6), "sequence, camera metadata or ordinal")
        regular = rows[:-1] if full else rows
        check(np.all(regular[:,74:78] == 0) and np.all(regular[:,78] == a[0,78]) and not (a[0,78]&1),
              "bad CRC field, flag or false terminal")
        payload = before[:,146:-4].reshape(-1,7)[:count*240]
        check(rows[:,162:-4].tobytes() == payload[:,[0,1,4,5,6]].tobytes(),
              "raw luma, Q6 or confidence changed")
        xyz = regular[:,82:162].tobytes() + (rows[-1,146:162].tobytes() if full else b"")
        legacy_xyz = before[:-1,82:146].tobytes()
        check(xyz == legacy_xyz[:len(xyz)], "wrong E99 XYZ8 offset, count or point")
        if not full:
            continue
        check(rows[-1,74:80].tobytes() == before[-1,74:80].tobytes()
              and rows[-1,82:146].tobytes() == before[-1,82:146].tobytes(), "changed final certificate")
        pixels = restore(rows, maps)
        head = wire.HEAD.unpack_from(rows[-1,50:])
        blob = pixels.tobytes()
        check(blob == before[:,146:-4].tobytes() and head[9] == zlib.crc32(blob)
              and head[7] == 99 and head[10] & 1, "changed map or seven-byte CRC")
        check(len(xyz) == 12792*8 and xyz == reference(pixels["disp_q"],pixels["conf"],coeff).tobytes(),
              "point-selection or coordinate mismatch")
        cert = wire.certificate(rows[-1,82:146], pixels, head[6], head[8])
        check(cert["tick"] == pair[seq][3] and cert["alert_ms"] <= 50 and
              cert["commit_ticks"] <= dvp.pins.INTERVAL+7830, "latency")
        camera.append(head[9])
        display.append(old.screen_crc(pixels, cert))
        alerts.append(cert["alert_ticks"])
        commit.append(cert["commit_ticks"])
    lookup = {crc:j for j,crc in enumerate(data["scan_crcs"])}
    check([display[lookup[x[1]]] for x in baseline["SCREEN"]] == [x[1] for x in events["SCREEN"]]
          and old_at == len(a) and new_at == len(b) and alerts == data["alert_ticks"],
          "changed raster, incomplete wire accounting or alerts")
    row.update(camera_crc=camera, video_crc=display, alert_cycles=alerts, commit_cycles=commit,
               trace=sha(actual), frames=sha(generated))
    return row


def proof(d, single=None):
    binary = dvp.audited(d)
    fixture = old.original()
    maps, coeff = old.optical(d)
    reference_wire = old.pinned(old.SWIFT/"pin_trial/0/packets.bin", fixture[0]["frames"])
    control = np.frombuffer(reference_wire, "u1").reshape(5,1600,1494)
    if single is not None:
        return inspect(d, single, fixture[single], maps, coeff, control)
    rows = [inspect(d,i,t,maps,coeff,control) for i,t in enumerate(fixture)]
    check(sum(len(t["accepted"]) for t in rows) == 34 and dvp.audited(d) == binary,
          "incomplete run or changed model")
    return dict(run=d.name, tests=rows, complete=34, bad_lines=6, camera_pixels=34*640*480,
                packets=sum(t["packets"] for t in rows), scans=sum(t["scans"] for t in rows),
                clock_hz=float(dvp.pins.RATE), model=binary, trial=sha(raw(home(d)/"trial.json")),
                physical=False, modeled_sccb=True, parent=old.DATA, script=sha(raw(Path(__file__))),
                shared=sha(raw(Path(old.__file__))))


def verify(d, seal=False):
    result = proof(d)
    record = home(d)/"packets.json"
    if seal:
        create(record, json.dumps(result, indent=2, sort_keys=True).encode("ascii"))
    check(json.loads(raw(record)) == result, "changed packet evidence")
    return result, sha(raw(record))


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("run")
    opt = p.add_mutually_exclusive_group()
    opt.add_argument("--case", type=int, choices=range(8))
    opt.add_argument("--seal", action="store_true")
    args = p.parse_args()
    d = run_path(args.run)
    if args.case is not None:
        print(proof(d,args.case))
    else:
        result, digest = verify(d,args.seal)
        print("PASS OSR2",result["complete"],result["packets"],result["scans"],digest)
