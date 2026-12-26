"""Standalone synthetic OSR3 FIFO, projector and Ethernet byte regression.

Default exercises bounded bursts. --full adds one complete VGA transaction.
inspect(d) and --verify replay evidence in memory without invoking a simulator.
"""
import argparse
from datetime import datetime
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import struct
import subprocess
import sys
import zlib

sys.dont_write_bytecode = True
import osr3_codec as codec
from osr3_codec import check

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
OUT = ROOT/".sim_out/v19"
HW = ROOT/"hardware/pds_board_vga64"
RTL = [HW/"contest_v19"/("osr3_"+s+"_v19.v") for s in ("queue", "mac", "xyz12", "pack")]
RTL += [HW/"contest_v11/xyz8_v12.v", HW/"contest_v9/contest_crc_v9.v"]
BENCHES = [HERE/"osr3_tx_mac.sv", HERE/"osr3_tx_queue.sv"]
SOURCES = [*RTL, *BENCHES, Path(__file__).resolve(), Path(codec.__file__), HERE/"osr3_regression.py"]
SELECT = (0, 1, 2, 4, 13, 533, 1064, 1065, 1066)
CAL = 0x53494d35
COEFF = tuple(n*65536 for n in (30, 30*315, 30*251, 30*620))
MAC_ID = 0x12345678
SEQ = 0xffffffff
BLACK = b"\xff"+bytes(7)
GMII = 1478
PROFILE = codec.Profile(CAL, True, COEFF, 30*620*64)


def sha(blob):
    return hashlib.sha256(blob).hexdigest()


def checksum(ip):
    total = sum(struct.unpack(">10H", ip))
    while total >> 16:
        total = (total >> 16)+(total & 65535)
    return 65535 ^ total


def prefix():
    """Synthetic locally administered Ethernet and documentation-only addresses."""
    ethernet = b"\x55"*7+b"\xd5"+bytes.fromhex("0200000000020200000000010800")
    ip = bytearray(struct.pack(">BBHHHBBHII", 69, 0, 1452, 0, 0x4000, 64, 17, 0,
                               0xc0000201, 0xc0000202))
    ip[10:12] = checksum(ip).to_bytes(2, "big")
    check(checksum(ip) == 0, "synthetic IP checksum")
    return ethernet+ip+struct.pack(">4H", 52010, 52010, 1432, 0)


def gmii(udp):
    frame = prefix()+udp
    check(len(frame)+4 == GMII, "bad fixture length")
    return frame+zlib.crc32(frame[8:]).to_bytes(4, "little")


def raw_words(start, n):
    """Symbol-domain stress data. The full case separately uses the E98 oracle."""
    buf = bytearray()
    for i in range(start, start+n):
        q = 128+(i*667+19) % 6016
        c = (0x43 | ((i*53) & 0xac)) if i % 7 else 2
        if i//24 % 17 == 0:
            q, c = 65535, 0xaa
        elif i//24 % 11 == 1:
            q, c = 128, 0xc3
        elif i % 8 == 0:
            q, c = 0, 0x42
        elif i % 19 == 0:
            q, c = 6143, 0xef
        elif i % 5 == 0:
            c = 0x52
        buf.extend(struct.pack("<IHB", (i*81512347+193) & 0xffffffff, q, c))
    return bytes(buf)


def xyz(raw, ordinal):
    points = bytearray()
    step, ox, oy, fb = COEFF
    for group in range(12):
        choices = []
        for offset in (9, 15, 3, 21):
            j = 24*group+offset
            q, c = struct.unpack_from("<HB", raw, 7*j+4)
            if 128 <= q < 6144 and c & 0x12 == 2:
                choices.append((4*(c & 1)+(c >> 6), j, q, c))
        if not choices:
            points.extend(BLACK)
            continue
        _, local, q, c = max(choices, key=lambda entry: entry[0])
        index = ordinal*288+local
        y, x = divmod(index, 640)
        def project(value):
            magnitude = (abs(value)+128*q)//(256*q)
            return -magnitude if value < 0 else magnitude
        points.extend(struct.pack(">BBhhH", index % 192, c, project(x*step-ox),
                                  project(y*step-oy), project(fb)))
    return bytes(points)


def packet(seq, ordinal, skew, raw, cert=b"", crc=0):
    tail = ordinal == 1066
    check(len(raw) == 7*(192 if tail else 288), "sample count")
    side = cert+bytes(32) if tail else xyz(raw, ordinal)
    app = codec.HEADER.pack(b"OSR3", seq, ordinal, 1067, 640, 480, CAL, 99,
                            skew, crc, 30+tail, 6, 9, 5)
    body = b"".join(codec.pack_pair(raw, j) for j in range(0, len(raw), 14))
    return gmii(app+side+body+bytes(432 if tail else 0))


def mac_set():
    tags, pairs, expected = [], [], []
    for ordinal in SELECT:
        tail = ordinal == 1066
        raw = raw_words(288*ordinal, 192 if tail else 288)
        cert = bytes((n*37+ordinal) & 255 for n in range(64))
        crc = 0x7acd1285 if tail else 0
        meta = struct.pack(">IHhI", MAC_ID, ordinal, -1, crc)
        tags.append((meta+cert).hex())
        for j in range(144):
            pair = codec.pack_pair(raw, 14*j) if j*14 < len(raw) else b"\xff"*9
            pairs.append(pair[::-1].hex())
        expected.append(packet(MAC_ID, ordinal, -1, raw, cert, crc))
    return tags, pairs, expected+[expected[-1], expected[1]]


def stimulus(full):
    if full:
        import osr3_regression as ref
        frame, profile, plan, _, _ = ref.synthetic()
        check(profile == PROFILE and frame.seq == SEQ, "synthetic profile drift")
        return frame, plan
    return codec.Frame(SEQ, -1, raw_words(0, 4*288), b"", bytes(64)), None


def fixtures(path, frame, full):
    tags, pairs, _ = mac_set()
    regs = [
        f"localparam [31:0] CAL=32'h{CAL:08x};",
        f"localparam [399:0] PFX=400'h{prefix().hex()};",
        f"localparam [21:0] STEP=22'd{COEFF[0]};",
        f"localparam [31:0] OX=32'd{COEFF[1]},OY=32'd{COEFF[2]},FB=32'd{COEFF[3]};",
        f"localparam [511:0] CERT=512'h{frame.certificate.hex()};",
        f"localparam integer TESTS={len(SELECT)},FULL={int(full)},PIXELS={len(frame.raw)//7};",
        f"localparam integer NOMINAL={1067 if full else 4};",
    ]
    inputs = {"binding.vh": regs, "tags.hex": tags, "pairs.hex": pairs,
              "raster.hex": (frame.raw[i:i+7][::-1].hex() for i in range(0, len(frame.raw), 7))}
    for name, lines in inputs.items():
        with (path/name).open("x", encoding="ascii", newline="\n") as stream:
            stream.write("\n".join(lines)+"\n")


def binaries():
    root = os.getenv("PG200_OSS", "D:/cerc01/oss-cad-suite" if os.name == "nt" else "")
    env = os.environ.copy()
    if root:
        env["PATH"] = os.pathsep.join((str(Path(root)/"bin"), str(Path(root)/"lib"), env["PATH"]))
    paths = {}
    for program in ("iverilog", "vvp"):
        exe = shutil.which(program, path=env["PATH"])
        check(exe, "missing "+program)
        paths[program] = Path(exe)
    return paths, env


def hashes(full):
    files = list(SOURCES)
    if full:
        import osr3_regression as ref
        files += [Path(m.__file__) for m in (ref.wire, ref.scene, ref.cloud_profile, ref.support_profile)]
    tools, _ = binaries()
    return ({p.name: sha(p.read_bytes()) for p in files},
            {name: sha(path.read_bytes()) for name, path in tools.items()})


def simulate(d, bench, full):
    tools, env = binaries()
    for key in ("TMP", "TEMP", "TMPDIR"):
        env[key] = str(d)
    def invoke(key, *args):
        flags = (subprocess.CREATE_NO_WINDOW | subprocess.BELOW_NORMAL_PRIORITY_CLASS) if os.name == "nt" else 0
        r = subprocess.run([tools[key], *args], cwd=d, env=env, capture_output=True, text=True,
                           timeout=900 if full else 90, creationflags=flags)
        check(r.returncode == 0 and not r.stderr.strip(), (r.stdout+r.stderr)[-1600:])
        return r.stdout
    out = invoke("iverilog", "-g2012", "-Wall", "-Wno-timescale", "-s", bench.stem,
                 "-o", "test.vvp", bench, *RTL)
    check(not out.strip(), out[-1200:])
    lines = invoke("vvp", "test.vvp").splitlines()
    check(lines and len(lines) <= 2 and (len(lines) == 1 or "$finish" in lines[-1]), str(lines)[:400])
    with (d/(bench.stem+".txt")).open("x", encoding="ascii", newline="\n") as stream:
        stream.write(lines[0]+"\n")
    print(lines[0], flush=True)


def expect_frame(blob, index, expected):
    packet_bytes = blob[index*GMII:(index+1)*GMII]
    check(len(packet_bytes) == GMII and packet_bytes[:50] == prefix(), f"prefix {index}")
    check(checksum(packet_bytes[22:42]) == 0 and packet_bytes[46:48] == b"\x05\x98", "IP/UDP")
    check(zlib.crc32(packet_bytes[8:-4]) == int.from_bytes(packet_bytes[-4:], "little"), f"FCS {index}")
    if packet_bytes != expected:
        k = next(j for j, (x, y) in enumerate(zip(packet_bytes, expected)) if x != y)
        raise ValueError(f"GMII mismatch {index} byte {k} got {packet_bytes[k]:02x}, wanted {expected[k]:02x}")


def prefix_burst(src, seq, shift, count, mask):
    raw = bytearray((src*(1+2016*count//len(src)))[:2016*count])
    for i in range(0, len(raw), 7):
        raw[i] ^= mask
    return [packet(seq, j, shift, raw[2016*j:2016*(j+1)]) for j in range(count)]


def replay(d, full, frame, plan):
    sources, tools = hashes(full)
    def body(name):
        path = d/name
        check(path.is_file() and path.resolve() == path, "indirect evidence")
        return path.read_bytes()
    evidence = {name: sha(body(name)) for name in (
        "mac.bin", "gmii.bin", "slots.txt", "osr3_tx_mac.txt", "osr3_tx_queue.txt")}
    mac = body("mac.bin")
    expected = mac_set()[2]
    check(len(mac) == len(expected)*GMII, "MAC length")
    check(body("osr3_tx_mac.txt") == f"MAC {len(expected)} 7 1478 12\n".encode(), "MAC fault tests")
    for i, b in enumerate(expected):
        expect_frame(mac, i, b)
    blob = body("gmii.bin")
    nominal = [gmii(x) for x in codec.packets(frame, PROFILE)] if full else prefix_burst(frame.raw, SEQ, -1, 4, 0)
    before = prefix_burst(frame.raw, 0xfffffffe, 1, 3, 0x35)
    after = prefix_burst(frame.raw, 0, 0, 1, 0xb6)
    stress = prefix_burst(frame.raw, 2, 0, 27, 0xd2)
    packets = before+nominal+after+stress
    check(len(blob) == GMII*len(packets), "queue wire length")
    for i, b in enumerate(packets):
        expect_frame(blob, i, b)
    if full:
        udp = [blob[i*GMII+50:(i+1)*GMII-4] for i in range(3, 1070)]
        check(codec.receive(udp, PROFILE, frame.seq, plan) == frame, "full frame")
        check(zlib.crc32(frame.raw) == int.from_bytes(udp[-1][24:28], "big"), "raw CRC")
        check(udp[-1][32:96] == frame.certificate and
              b"".join(d[32:128] for d in udp[:-1]) == frame.xyz, "certificate/XYZ")
    log = body("osr3_tx_queue.txt").decode().split()
    check(log[0] == "QUEUE", "queue summary")
    seen, peak, high, drains, cut, commits, rejects, overruns, overlap = map(int, log[1:])
    check(seen == len(packets) and 0 < peak < 26 and high == 27 and 0 < drains < 27
          and 2 <= overlap <= peak and 200 <= cut <= 210 and
          (commits, rejects, overruns) == (int(full), 5-int(full), 0),
          "FIFO/cancellation accounting")
    lines = [tuple(map(int, s.split())) for s in body("slots.txt").splitlines()]
    check([t[0] for t in lines] == [1]*(seen-27)+[3]*27 and all(t[2] == GMII for t in lines),
          "queue log")
    ticks = [t[1] for t in lines]
    gaps = [v-u for u, v in zip(ticks, ticks[1:])]
    normal = gaps[:seen-28]
    check(min(normal) == 2592 and min(gaps) >= 1490 and min(gaps[-26:]) < 2592,
          "slot cadence or emergency drain")
    return dict(synthetic=True, full=full, physical=False, sources=sources, tools=tools,
                evidence=evidence, mac_direct=len(expected), mac_faults=7, queue_negative=10,
                packets=len(nominal), fcs=len(nominal), total_gmii_packets=seen+len(expected),
                total_gmii_bytes=len(blob)+len(mac), fifo_peak=peak, emergency_peak=high,
                drain_grants=drains, gap_min_all=min(gaps), slot_min=min(normal), slot_max=max(normal),
                xyz_bytes=(len(nominal)-int(full))*96, commits=commits, aborts=rejects,
                disconnected_bytes=cut, overlap_slots=overlap, nominal_overruns=overruns, wire_bytes=GMII,
                raw_bytes=len(frame.raw), raw_crc32=zlib.crc32(frame.raw) if full else None,
                certificate=sha(frame.certificate) if full else None,
                xyz=sha(frame.xyz) if full else None)


def inspect(d):
    """Read-only evidence replay. No commands, compilation or device operations."""
    d = Path(d)
    check(d.parent == OUT and d.is_dir() and d.resolve() == d and
          re.fullmatch(r"osr3_tx_\d{8}_\d{6}_\d{6}", d.name), "unbound evidence directory")
    p = d/"report.json"
    check(p.is_file() and p.resolve() == p, "unbound receipt")
    report = json.loads(p.read_bytes())
    full = report["full"]
    check(type(full) is bool, "unrecognized coverage")
    result = replay(d, full, *stimulus(full))
    check(report == result, "evidence changed")
    return result


def run(full):
    check(OUT.is_dir() and OUT.resolve() == OUT, "output path")
    d = OUT/("osr3_tx_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
    d.mkdir()
    check(d.resolve().parent == OUT, "indirect directory")
    print("OSR3 TX", d.name, "full" if full else "short", flush=True)
    before = hashes(full)
    frame, plan = stimulus(full)
    try:
        fixtures(d, frame, full)
        for bench in BENCHES:
            simulate(d, bench, full)
        result = replay(d, full, frame, plan)
        check(before == (result["sources"], result["tools"]), "inputs changed")
        with (d/"report.json").open("x", encoding="ascii", newline="\n") as output:
            json.dump(result, output, sort_keys=True, indent=2)
            output.write("\n")
        check(json.loads((d/"report.json").read_bytes()) == result, "receipt")
        return result
    finally:
        for name in ("pairs.hex", "tags.hex", "raster.hex", "binding.vh", "test.vvp"):
            p = d/name
            check(p.resolve().parent == d, "unsafe temporary path")
            p.unlink(missing_ok=True)


if __name__ == "__main__":
    for key in ("OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "OMP_NUM_THREADS", "NUMEXPR_NUM_THREADS"):
        os.environ[key] = "1"
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--full", action="store_true")
    mode.add_argument("--verify")
    args = parser.parse_args()
    result = inspect(OUT/args.verify) if args.verify else run(args.full)
    print("PASS OSR3 TX", result["packets"], "nominal,", result["total_gmii_packets"], "total")
