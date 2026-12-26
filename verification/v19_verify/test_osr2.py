"""OSR2 packet oracle for all 1280 ordinals, including every row crossing."""
import argparse
import json
import os
from pathlib import Path
import re
import subprocess
import zlib

import stage_osr2 as design
from stage_osr2 import check, sha
from stage_osr import LANE, CLOUD, CORE, checksum
from test_mac import reference, np, wire

TB = Path(__file__).with_name("tb_osr2.sv")
UNITS = (CORE, design.MAC, design.XYZ, LANE.name, CLOUD.name)


def inputs():
    gen = np.random.default_rng(230617)
    a = gen.integers(0, 256, (1280, 240, 7), dtype="u1")
    frame = a.reshape(-1).view(wire.DTYPE)
    frame["disp_q"] = gen.integers(128, 6144, len(frame), dtype="u2")
    frame["disp_q"][::9] = 65535
    frame["conf"][::5] = 195
    # Include all-invalid ties and two independently valid terminal groups.
    frame["conf"][:24] = 0
    frame["conf"][-240:] = 195
    frame["disp_q"][-240:] = 900
    return a


def prove(d):
    manifest = design.verify(d)
    test = d/"packet"
    blob = (test/"wire.bin").read_bytes()
    check(len(blob) == 1280*1366, "wire length")
    bound = (d/"src"/CORE).read_text("ascii")
    token, = re.findall(r"PREFIX\(400'h([a-f0-9]+)\)", bound)
    prefix = bytes.fromhex(token)
    coeff = tuple(int(x) for x in re.findall(r"(?:22|32)'d(\d+)", bound))
    check(len(coeff) == 4 and len(prefix) == 50 and not checksum(prefix[22:42]) and
          int.from_bytes(prefix[24:26], "big") == 1340 and int.from_bytes(prefix[46:48], "big") == 1320,
          "OSR2 network lengths")
    pixels = inputs()
    frame = pixels.reshape(-1).view(wire.DTYPE).reshape(480, 640)
    points = reference(frame["disp_q"], frame["conf"], coeff).tobytes()
    check(len(points) == 12792*8 and points[:8] == b"\xff"+bytes(7)
          and points[-16] != 255 and points[-8] != 255, "bad XYZ vectors")
    for i, src in enumerate(pixels):
        last = i == 1279
        head = wire.HEAD.pack(b"OSR2", 0x395ba240+i, i, 1280, 640, 480, 0x81a34f92,
                              99, -1, 0x76b4d18c if last else 0, 30+int(last), 6, 5, 4)
        cert = bytes((11*j+7*i) & 255 for j in range(64)) if last else b""
        side = cert + points[i*80:i*80+80]
        payload = prefix+head+side+src[:, [0,1,4,5,6]].tobytes()
        expected = payload + zlib.crc32(payload[8:]).to_bytes(4, "little")
        actual = blob[1366*i:1366*(i+1)]
        if actual != expected:
            k = next(k for k,(left, right) in enumerate(zip(expected, actual, strict=True)) if left != right)
            raise ValueError(f"OSR2 packet {i} byte {k} got {actual[k]} expected {expected[k]}")
    return dict(run=manifest["run"], source=sha((d/"assembly.json").read_bytes()),
                tb=sha(TB.read_bytes()), checker=sha(Path(__file__).read_bytes()),
                wire=sha(blob), points=sha(points), packets=1280, xyz=12792, physical=False)


def verify_test(d):
    proof = prove(d)
    check(json.loads((d/"packet/receipt.json").read_bytes()) == proof, "OSR2 MAC receipt changed")
    return proof


def run(d):
    design.verify(d)
    test = d/"packet"
    test.mkdir()
    oss = Path(os.getenv("PG200_OSS", "D:/cerc01/oss-cad-suite"))/"bin"
    (test/"pixels.hex").write_text("".join(bytes(row[::-1]).hex()+"\n"
                                  for row in inputs().reshape(-1, 7)), "ascii")
    (test/"blocks.hex").write_text("".join(f"{v:04x}\n" for v in range(1280)), "ascii")
    for cmd in ([oss/"iverilog.exe", "-g2012", "-s", "tb_osr2", "-o", "test.vvp", TB,
                *(d/"src"/p for p in UNITS)], [oss/"vvp.exe", "test.vvp"]):
        env = dict(os.environ, PATH=f"{oss};{oss.parent}/lib;"+os.environ["PATH"])
        p = subprocess.run(cmd, cwd=test, env=env, timeout=900, capture_output=True, text=True,
                           creationflags=subprocess.CREATE_NO_WINDOW | subprocess.BELOW_NORMAL_PRIORITY_CLASS)
        check(not p.returncode and not re.search(r"error|expects|pruning|padding|FATAL", p.stdout+p.stderr, re.I),
              p.stderr[-500:]+p.stdout[-250:])
    check(p.stdout.count("PASS OSR2 bytes") == 1, "incomplete MAC exercise")
    result = prove(d)
    with (test/"receipt.json").open("x", encoding="ascii") as fp:
        json.dump(result, fp, sort_keys=True, indent=2)
    return result


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("run")
    cli.add_argument("--verify", action="store_true")
    args = cli.parse_args()
    print((verify_test if args.verify else run)(design.run_path(args.run)))
