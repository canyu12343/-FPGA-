"""Synthetic DVP horizontal-blanking stress, never a camera configuration.

The board design, row count, clocks, exposure controls and measured grids are
fixed. Only shorten the generated blanking between HREF pulses. In particular
this test does not assert that OV5640 supports the simulated input intervals.
It is intended to identify a downstream cadence ceiling without reflashing.
"""
import argparse
import json
import os
from pathlib import Path
import subprocess
import zlib

import board19_stream as stream
import board19_packets as packets
from board19_pins import change, check, raw, sha, create, OUT, run_path, home, command
from test_mac import np, wire

HTS = (1328, 1592, 1660)
FRAMES = 5


def location(d, hts):
    path = OUT/("board19_gap_"+d.name[5:]+"_"+str(hts))
    check(path.resolve() == path, "indirect result")
    return path


def recipe(d, hts):
    check(hts in HTS and 2*hts > 784+1280, "unsafe synthetic blanking")
    source, data, targets, desc = stream.recipe(d)
    # Only advance the synthetic DVP source between complete row bursts.
    # Camera sampling stays at 78.4 MHz and the original model is untouched.
    source = change(source, b"LINE=3792", b"LINE="+str(2*hts).encode())
    source = change(source, b"count==50", b"count==5")
    source = change(source, b"std::fprintf(stderr,\"BUSY ", br'''std::fprintf(stderr,
                    "LIMIT %u %u %u %u %u %u %llu\n",done,launched,accepted,seen,packets,
                    unsigned(d.ticket), (unsigned long long)d.o_mono_time);
                std::fprintf(stderr,"BUSY ''')
    data = data[:FRAMES*2*packets.N]
    desc["args"][1] = str(FRAMES)
    desc.update(cases=FRAMES, driver=sha(source), stimulus=sha(data), hts=hts,
                input_fps=78400000/(984*hts), gap_checker=sha(raw(Path(__file__))))
    return source, data, targets, desc


def inspect(d, hts):
    folder = location(d, hts)
    source, _, _, info = recipe(d, hts)
    check(source == raw(folder/"gap.cpp"), "invalid gap fixture")
    trace = raw(folder/"trace.txt")
    payload = raw(folder/"packets.bin")
    info.update(binary=sha(raw(folder/"gap.exe")), trace=sha(trace), wire=sha(payload))
    check(json.loads(raw(folder/"fixture.json")) == info, "gap fixture changed")
    report = dict(input_fps=info["input_fps"], hts=hts, synthetic=True, board=False,
                  sensor_feasibility=None, manifest=sha(raw(folder/"fixture.json")))
    if b"TOTAL " not in trace:
        report.update(complete=False, diagnostic=trace.decode("ascii").splitlines()[-8:])
        return report
    observed = packets.parse(trace)
    total, = observed["TOTAL"]
    pairs = {q[0]: q for q in observed["PAIR"]}
    ids = [f[0] for f in observed["FRAME"]]
    check(ids == list(range(4, 4+FRAMES)) and total[1] == FRAMES*1600
          and total[2] == len(payload) == total[1]*1110 and total[8:12] == [FRAMES, 3, FRAMES, 0]
          and total[13:] == [0, 0], "wrong frame accounting")
    source_wire = raw(home(d)/"0/packets.bin")
    old = np.frombuffer(source_wire, "u1").reshape(-1, 1110)
    new = np.frombuffer(payload, "u1").reshape(-1, 1110)
    check(np.array_equal(old[:, :82], new[:, :82]) and
          np.array_equal(old[:, 146:-4], new[:, 146:-4]) and
          all(zlib.crc32(row[8:-4]) == int.from_bytes(row[-4:], "little") for row in new),
          "depth payload, transport header or packet FCS changed")
    maps, _ = packets.optical(d)
    for j, seq in enumerate(ids):
        group = new[j*1600:(j+1)*1600]
        check(np.array_equal(old[j*1600:(j+1)*1600-1, 82:146], group[:-1, 82:146]), "XYZ mismatch")
        raw_pixels = packets.unpack(group, maps)
        head = wire.HEAD.unpack_from(group[-1, 50:])
        cert = wire.certificate(group[-1, 82:146], raw_pixels, head[6], head[8])
        check(cert["tick"] == pairs[seq][3] and head[9] == zlib.crc32(raw_pixels.tobytes()),
              "capture timestamp or map reconstruction mismatch")
    distinct = []
    for _, crc, _ in observed["SCREEN"]:
        if not distinct or distinct[-1] != crc:
            distinct.append(crc)
    reference = packets.parse(raw(home(d)/"0/trace.txt"))
    expected = list(dict.fromkeys(row[1] for row in reference["SCREEN"]))
    check(distinct == expected, "missing, torn or out-of-order live raster")
    commits = [row[1] for row in observed["FRAME"]]
    tails = [row[1] for row in observed["TAIL"]]
    report.update(complete=True, commits=len(ids), packets=total[1], queue_peak=total[3],
                  raw_peak=total[6], wait_max=observed["WAIT"][0][1], scans=total[12],
                  post=observed["POST"][0], commit_fps=27000000*(FRAMES-1)/(commits[-1]-commits[0]),
                  tail_fps=125000000*(FRAMES-1)/(tails[-1]-tails[0]))
    return report


def run(d, hts):
    source, data, targets, info = recipe(d, hts)
    wd = location(d, hts)
    wd.mkdir()
    create(wd/"gap.cpp", source)
    obj = home(d)/"obj"
    oss = Path(os.getenv("PG200_OSS", "D:/cerc01/oss-cad-suite"))
    mingw = Path(os.getenv("PG200_MINGW", "D:/computer/mingw64/bin"))
    inc = oss/"share/verilator/include"
    env = dict(os.environ, PATH=os.pathsep.join([str(mingw), str(oss/"bin"), os.environ["PATH"]]))
    cmd = [mingw/"g++.exe", "-std=c++17", "-Wno-attributes", "-O2", "-I"+obj.as_posix(),
           "-I"+inc.as_posix(), "-I"+(inc/"vltstd").as_posix(),
           wd/"gap.cpp", *targets, "-lpsapi", "-o", wd/"gap.exe"]
    command(cmd, wd, env, wd/"compile.log")
    print("Synthetic HREF stress", hts, info["input_fps"], flush=True)
    with (wd/"packets.bin").open("xb") as output, (wd/"trace.txt").open("xb") as trace:
        result = subprocess.run([wd/"gap.exe", *info["args"]], cwd=wd, env=env,
                                input=data, stdout=output, stderr=trace, timeout=1800,
                                creationflags=subprocess.CREATE_NO_WINDOW | subprocess.IDLE_PRIORITY_CLASS)
    info.update(binary=sha(raw(wd/"gap.exe")), trace=sha(raw(wd/"trace.txt")), wire=sha(raw(wd/"packets.bin")))
    create(wd/"fixture.json", json.dumps(info, sort_keys=True, indent=2).encode())
    report = inspect(d, hts)
    check((result.returncode == 0) == report["complete"], "driver disagrees with parser")
    create(wd/"report.json", json.dumps(report, sort_keys=True, indent=2).encode())
    return report


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("run")
    p.add_argument("--simulate", action="store_true")
    p.add_argument("--hts", type=int, choices=HTS, nargs="+", default=HTS)
    a = p.parse_args()
    for ht in a.hts:
        print((run if a.simulate else inspect)(run_path(a.run), ht), flush=True)
