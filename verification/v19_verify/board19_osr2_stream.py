"""50-exposure OSR2 regression against a previously sealed OSR1 stream.

Both runs use the same synthetic images and rational five-clock schedule.
The DUT is the audited OSR2 build. Relink only the host-side instrumentation.
No camera, Ethernet, or programming operations.
"""
import argparse
import json
import os
from pathlib import Path
import subprocess
import zlib

import board19_pins as first
import board19_packets as frames
import board19_stream as stream
import board19_steady as steady
import board19_osr2_pins as model
import board19_osr2_packets as packed
from board19_pacing import burst
from board19_pins import OUT, check, change, create, raw, sha, command
from test_mac import np, wire


def location(d):
    path = OUT/("board19_osr2_stream_"+d.name[5:])
    check(path.resolve() == path, "indirect result")
    return path


def adapt(data):
    for old, new, count in ((b"1110",b"1366",2), (b"1122",b"1378",1), (b"1744u",b"2160u",1),
                            (b"*1600",b"*1280",2), (b"?1599:0",b"?1279:0",1)):
        data = change(data, old, new, count)
    return change(data, b"prev_mac=mac_clocks;octets=0;",
                  br'''std::fprintf(stderr,"MAC %llu\n",(unsigned long long)mac_clocks);
                        prev_mac=mac_clocks;octets=0;''')


def recipe(d, base):
    model.audited(d)
    root = model.home(d)
    source, stimulus, _, prev = stream.recipe(base)
    check(adapt(raw(first.home(base)/"src/classic.cpp")) == raw(root/"src/classic.cpp"),
          "unexpected change in the pin driver")
    cpp = change(change(adapt(source), b"packets%1600", b"packets%1280"),
                 b"packets/1600", b"packets/1280")
    obj = root/"obj"
    sources = sorted(obj.glob("*.cpp"))
    targets = [obj/(n+".o") for n in ("verilated", "verilated_threads", *(f.stem for f in sources))]
    files = [root/"signed.json",root/"trial.json",root/"packets.json",
             *(obj.glob("*.h")),*sources,*targets]
    check(len(targets) >= 6 and len(files) == len({f.name for f in files}), "missing model")
    info = dict(run=d.name, inputs={f.name:sha(raw(f)) for f in files}, args=prev["args"],
                predecessor=prev, script=sha(raw(Path(__file__))), driver=sha(cpp),
                prior=sha(raw(stream.location(base)/"continuous.json")))
    return cpp, stimulus, targets, info


def simulate(d, base):
    cpp, data, targets, info = recipe(d, base)
    path = location(d)
    path.mkdir()
    create(path/"stream.cpp", cpp)
    obj = model.home(d)/"obj"
    oss = Path(os.getenv("PG200_OSS", "D:/cerc01/oss-cad-suite"))
    mingw = Path(os.getenv("PG200_MINGW", "D:/computer/mingw64/bin"))
    inc = oss/"share/verilator/include"
    env = dict(os.environ, PATH=os.pathsep.join([str(mingw), str(oss/"bin"), os.environ["PATH"]]))
    cmd = [mingw/"g++.exe", "-std=c++17", "-Wno-attributes", "-O2",
           "-I"+obj.as_posix(), "-I"+inc.as_posix(), "-I"+(inc/"vltstd").as_posix(),
           path/"stream.cpp", *targets, "-lpsapi", "-o", path/"stream.exe"]
    command(cmd, path, env, path/"compile.log")
    info["binary"] = sha(raw(path/"stream.exe"))
    create(path/"fixture.json", model.pins.dump(info))
    with (path/"packets.bin").open("xb") as output, (path/"trace.txt").open("xb") as trace:
        p = subprocess.run([path/"stream.exe", *info["args"]], env=env, cwd=path,
                           input=data, stdout=output, stderr=trace, timeout=5400,
                           creationflags=subprocess.CREATE_NO_WINDOW | subprocess.IDLE_PRIORITY_CLASS)
    check(p.returncode == 0, str(raw(path/"trace.txt")[-350:]))


def inspect(d, base):
    cpp, _, _, info = recipe(d, base)
    path, old = location(d), stream.location(base)
    info["binary"] = sha(raw(path/"stream.exe"))
    check(raw(path/"stream.cpp") == cpp and raw(path/"fixture.json") == model.pins.dump(info),
          "fixture changed")
    older = steady.inspect(base)
    check(json.dumps(older,sort_keys=True,indent=2).encode("ascii") == raw(old/"continuous.json"),
          "OSR1 continuous reference changed")
    _, fixture = packed.verify(d)
    tx = raw(path/"trace.txt")
    b, a = frames.parse(tx), frames.parse(raw(old/"trace.txt"))
    check(set(b) == set(a)|{"MAC"} and all(b[k] == a[k] for k in (
        "PAIR","FRAME","BANK","SCREEN","WAIT","POST")), "camera, depth, alert or screen changed")
    n = stream.COUNT
    total, = b["TOTAL"]
    slots, = b["SLOT"]
    mac = [t for t, in b["MAC"]]
    gaps = [v-u for u,v in zip(mac,mac[1:])]
    check(n == 50 and total[:3] == [n,n*1280,n*1280*1366] and 0 < total[3] < 26
          and total[4:] == a["TOTAL"][0][4:] and len(mac) == n*1280 and min(gaps) >= 2160
          and slots == [min(gaps),max(gaps),0,len(gaps)] and burst(mac,100000) <= 6
          and burst(mac,1000000) <= 58, "send occupancy or pacing")
    ticks = [t[3] for t in b["PAIR"][3:3+n]]
    sent = b["TAIL"]
    check([v[0] for v in sent] == list(range(1,n+1))
          and [v[1]-t for v,t in zip(sent,mac[1279::1280],strict=True)] == [1366]*n,
          "unexpected tail timing")
    prior = np.frombuffer(raw(old/"packets.bin"), "u1").reshape(n,1600,1110)
    source = np.frombuffer(raw(model.home(d)/"0/packets.bin"), "u1").reshape(5,1280,1366)
    data = raw(path/"packets.bin")
    samples = np.frombuffer(data, "u1").reshape(n,1280,1366)
    maps, _ = frames.optical(d)
    for i,(before, rows) in enumerate(zip(prior,samples,strict=True)):
        ref = source[i%5]
        check(np.array_equal(rows[:,:54],ref[:,:54]) and np.array_equal(rows[:,58:82],ref[:,58:82])
              and np.all(rows[:,54:58] == before[0,54:58]) and np.array_equal(rows[-1,82:146],before[-1,82:146])
              and np.array_equal(rows[:,162:-4].reshape(-1,5),before[:,146:-4].reshape(-1,5)),
              "frame header, certificate, raw luma, confidence or Q6 changed")
        xyz = rows[:-1,82:162].tobytes()+rows[-1,146:162].tobytes()
        check(xyz == before[:-1,82:146].tobytes() and
              all(zlib.crc32(row[8:-4]) == int.from_bytes(row[-4:],"little") for row in rows),
              "XYZ8 or FCS mismatch")
        pixels = packed.restore(rows,maps)
        h = wire.HEAD.unpack_from(rows[-1,50:])
        c = wire.certificate(rows[-1,82:146],pixels,h[6],h[8])
        check(zlib.crc32(pixels.tobytes()) == h[9] and c["tick"] == ticks[i],
              "full CRC or timestamp mismatch")
    return dict(run=d.name, fixture=fixture, prior=info["prior"], script=info["script"],
                model=sha(raw(path/"fixture.json")), trace=sha(tx), wire=sha(data),
                exposures=n, simulated=True, hardware=False, fifo=total[3], slots=slots,
                tx_packets=len(mac), peak_100us=burst(mac,100000), peak_1ms=burst(mac,1000000),
                tx_fps=steady.throughput([v[1] for v in sent],125e6),
                capture_to_mac_tail=steady.describe([v[2]-t for v,t in zip(sent,ticks,strict=True)]),
                displayed=older["distinct_updates"], first_second=older["first_complete_window"],
                scans=older["scans"], fps=older["commit_fps"])


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("run")
    p.add_argument("previous")
    p.add_argument("--simulate",action="store_true")
    p.add_argument("--seal",action="store_true")
    opt = p.parse_args()
    d = model.run_path(opt.run)
    base = first.run_path(opt.previous)
    if opt.simulate:
        simulate(d, base)
    body = json.dumps(inspect(d,base),sort_keys=True,indent=2).encode("ascii")
    target = location(d)/"continuous.json"
    if opt.seal:
        create(target, body)
    check(raw(target) == body, "stream proof changed")
    print(sha(body),body.decode("ascii"))
