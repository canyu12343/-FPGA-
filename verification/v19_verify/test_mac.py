"""Icarus byte oracle, on an isolated V17-derived assembly, no network I/O."""
from dev_roll import np, require
import json
import os
import re
from pathlib import Path
import subprocess
import sys
import zlib

from geometry_v11.quality.cloud_profile import reference
import udp_contest_v9 as wire
from stage_osr import CORE, CLOUD, LANE, TOP, sha, checksum, run_path, verify

BLOCKS = (0, 1, 2, 3, 4, 9, 10, 19, 20, 599, 777, 980, 1598, 1599, 0, 1599)
TB = Path(__file__).with_name("tb_osr1.sv")


def inputs():
    gen = np.random.default_rng(15431)
    raw = gen.integers(0, 256, (len(BLOCKS), 192, 7), dtype="u1")
    a = raw.reshape(-1).view(wire.DTYPE)
    a["disp_q"] = gen.integers(128, 6144, len(a), dtype="u2")
    a["disp_q"][::9] = 65535
    a["conf"][::5] = 195
    return raw


def prove(d):
    manifest = verify(d)
    test = d/"packet"
    blob = (test/"wire.bin").read_bytes()
    require(len(blob) == 1110*len(BLOCKS), "wire length")
    bound = (d/"src"/CORE).read_text("ascii")
    prefix = bytes.fromhex(re.findall(r"PREFIX\(400'h([a-f0-9]+)\)", bound)[0])
    coeff = tuple(int(x) for x in re.findall(r"(?:22|32)'d(\d+)", bound))
    require(len(coeff) == 4 and checksum(prefix[22:42]) == 0 and
            int.from_bytes(prefix[24:26], "big") == 1084 and
            int.from_bytes(prefix[46:48], "big") == 1064, "network lengths")
    zero = np.zeros((480, 640), wire.DTYPE)
    for k, (i, src) in enumerate(zip(BLOCKS, inputs(), strict=True)):
        packet = blob[1110*k:1110*(k+1)]
        last = i == 1599
        head = wire.HEAD.pack(b"OSR1", 0x395ba240+k, i, 1600, 640, 480,
                              0x81a34f92, 99, -1, 0x76b4d18c if last else 0,
                              30+int(last), 6, 5, 3)
        if last:
            side = bytes((11*j+7*k) & 255 for j in range(64))
        else:
            zero.ravel()[i*192:i*192+192] = src.reshape(-1).view(wire.DTYPE)
            side = reference(zero["disp_q"], zero["conf"], coeff)[8*i:8*i+8].tobytes()
        frame = prefix+head+side+src[:, [0, 1, 4, 5, 6]].tobytes()
        expected = frame+zlib.crc32(frame[8:]).to_bytes(4, "little")
        if expected != packet:
            mismatch = next(n for n, (x, y) in enumerate(zip(expected, packet)) if x != y)
            raise ValueError(f"byte mismatch packet {k}, position {mismatch}")
    return dict(run=manifest["run"], tb=sha(TB.read_bytes()), checker=sha(Path(__file__).read_bytes()),
                wire=sha(blob), packets=len(BLOCKS), physical=False)


def verify_test(d):
    proof = prove(d)
    require(proof == json.loads((d/"packet/receipt.json").read_bytes()), "packet test changed")
    return proof


def run(d):
    verify(d)
    test = d/"packet"
    require(not (test/"receipt.json").exists() and not (test/"wire.bin").exists(), "prior run")
    test.mkdir(exist_ok=True)
    oss = Path(os.getenv("PG200_OSS", "D:/cerc01/oss-cad-suite"))/"bin"
    (test/"pixels.hex").write_text("".join(bytes(row[::-1]).hex()+"\n"
                                           for row in inputs().reshape(-1, 7)), encoding="ascii")
    (test/"blocks.hex").write_text("".join(f"{v:04x}\n" for v in BLOCKS), encoding="ascii")
    for args in ([oss/"iverilog.exe", "-g2012", "-s", "tb_osr1", "-o", "test.vvp", TB,
                  *(d/"src"/p for p in (CORE, TOP.name, LANE.name, CLOUD.name))],
                 [oss/"vvp.exe", "test.vvp"]):
        env = dict(os.environ, PATH=f"{oss};{oss.parent}/lib;"+os.environ["PATH"])
        subprocess.run(args, cwd=test, check=True, env=env, timeout=120,
                       creationflags=subprocess.CREATE_NO_WINDOW)
    info = prove(d)
    with (test/"receipt.json").open("x", encoding="ascii") as f:
        json.dump(info, f)
    print("PASS OSR1 IPv4/UDP, XYZ, terminal, 3072 raw tuples and Ethernet FCS", info["wire"])


if __name__ == "__main__":
    if sys.argv[1] == "--verify":
        print("VERIFIED", verify_test(run_path(sys.argv[2])))
    else:
        run(run_path(sys.argv[1]))
