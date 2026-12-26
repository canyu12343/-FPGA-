"""Derive an isolated OSR2 project. No network, camera or programmer calls."""
import argparse
from datetime import datetime
import json
from pathlib import Path
import re
import struct

import stage_osr as proto
from stage_osr import OUT, NEW, CORE, BRIDGE, check, sha, checksum

QUEUE = "contest_queue_v10.v"
MAC = "osr2_mac_v19.v"
XYZ = "osr2_xyz10_v19.v"
COUNT = 1280
SAMPLES = 240
BYTES = 1366
VERSION = 4


def run_path(run):
    check(re.fullmatch(r"osr2_\d{8}_\d{6}_\d{6}_s[123]", run), "unexpected OSR2 run")
    d = OUT/run
    check(d.resolve() == d, "indirect run")
    return d


def patch(data, old, new, n=1):
    check(data.count(old) == n, "unexpected source pattern "+old.decode("ascii"))
    return data.replace(old, new)


def prefix(old):
    check(len(old) == 50 and not checksum(old[22:42]) and old[24:26] == struct.pack(">H", 1084)
          and old[42:] == struct.pack(">4H", 52010, 52010, 1064, 0), "not the expected compact prefix")
    data = bytearray(old)
    data[24:26] = struct.pack(">H", 1340)
    data[46:48] = struct.pack(">H", 1320)
    data[32:34] = b"\0\0"
    data[32:34] = struct.pack(">H", checksum(data[22:42]))
    check(not checksum(data[22:42]), "IP checksum")
    return bytes(data)


def wrapper(data):
    field, = re.findall(rb"PREFIX\(400'h([a-f0-9]{100})\)", data)
    p = prefix(bytes.fromhex(field.decode("ascii")))
    body = patch(data, field, p.hex().encode("ascii"))
    return patch(body, b"osr1_mac_v19", b"osr2_mac_v19")


def guard(data):
    a = data.index(b"module hdmi_guard_tx(")
    z = data.index(b"endmodule", a)
    body = patch(data[a:z], b"pos==1110 && terminal", b"pos==1366 && terminal")
    # Positions 58..61 contain the big-endian ordinal and number of packets.
    for pos, old, new in ((53, "31", "32"), (58, "06", "04"), (59, "3f", "ff"),
                          (60, "06", "05"), (61, "40", "00")):
        def token(value):
            return f"{pos}:terminal<=terminal && octet==8'h{value};".encode("ascii")
        body = patch(body, token(old), token(new))
    return data[:a]+body+data[z:]


def queue(data):
    body = patch(data, b"BLOCKS=W*H/192", b"BLOCKS=W*H/240")
    body = patch(body, b"addr==191", b"addr==239", 2)
    # 17.280 us start spacing at 125 MHz. Keep an emergency drain for a
    # backlog above the observed maximum. The FIFO is still 32x256 slots.
    body = patch(body, b"parameter integer PERIOD=1744", b"parameter integer PERIOD=2160")
    body = patch(body, b"parameter integer HIGH=4", b"parameter integer HIGH=26")
    body = patch(body, b"// OSC9 only, TX clock", b"// OSR2, TX clock")
    body = patch(body, b"192-pixel blocks", b"240-pixel blocks")
    return body


def source(d):
    files, intermediate = proto.source(d)
    files[CORE] = wrapper(files[CORE])
    files[BRIDGE] = guard(files[BRIDGE])
    files[QUEUE] = queue(files[QUEUE])
    del files[proto.TOP.name]
    files[MAC] = (NEW/MAC).read_bytes()
    files[XYZ] = (NEW/XYZ).read_bytes()
    hashes = {k:sha(v) for k,v in files.items()}
    check(set(hashes) ^ set(intermediate["hdl"]) == {proto.TOP.name, MAC, XYZ} and
          {k for k in hashes if k in intermediate["hdl"] and hashes[k] != intermediate["hdl"][k]}
          == {CORE, BRIDGE, QUEUE}, "unreviewed OSR2 source delta")
    manifest = dict(intermediate, hdl=hashes, receiver_mode="OSR2", version=VERSION,
                    quiet_boundary="OSR2-1366/1279", packet_count=COUNT, samples=SAMPLES,
                    slot_ticks=2160, high_water=26,
                    source_generator=intermediate["generator"], generator=sha(Path(__file__).read_bytes()))
    return files, manifest


def verify(d):
    check(d == run_path(d.name), "invalid project")
    files, manifest = source(d)
    check(json.loads((d/"assembly.json").read_bytes()) == manifest, "stale manifest")
    check(set(p.name for p in (d/"src").iterdir()) == set(files), "unexpected project files")
    for k, b in files.items():
        p = d/"src"/k
        check(p.resolve(strict=True) == p and p.read_bytes() == b, "changed source "+k)
    return manifest


def stage(seed):
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    d = run_path(f"osr2_{stamp}_s{seed}")
    files, manifest = source(d)
    (d/"src").mkdir(exist_ok=False, parents=True)
    for name, data in files.items():
        with (d/"src"/name).open("xb") as file:
            file.write(data)
    with (d/"assembly.json").open("x", encoding="ascii") as file:
        json.dump(manifest, file, sort_keys=True, indent=2)
    verify(d)
    print(d.name)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    group = cli.add_mutually_exclusive_group(required=True)
    group.add_argument("--stage", type=int, choices=[1,2,3])
    group.add_argument("--verify")
    options = cli.parse_args()
    if options.stage:
        stage(options.stage)
    else:
        print(verify(run_path(options.verify))["run"])
