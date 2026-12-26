"""Isolated OSR1 assembly. No device, programming or capture commands.

An archived, routed V17 snapshot is mandatory for PDS. The packet-level
simulation has a separate public profile and doesn't need this snapshot.
"""
import argparse
import hashlib
import json
import re
import struct
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
NEW = ROOT/"hardware/pds_board_vga64/contest_v19"
OLD = ROOT/"hardware/pds_board_vga64/contest_v11"
BASE = "guard42_20261223_201951_375764_s1"
ID = "1ba52383f09ac839598e1602b6dbac652c80f4473c92a03aa99d70fb3b73b783"
OUT = ROOT/".sim_out/v19"
CORE = "contest_mac_v9.v"
TOP = NEW/"osr1_mac_v19.v"
LANE = OLD/"osc9_header_v12.v"
CLOUD = OLD/"xyz8_v12.v"
BRIDGE = "ms7210_v8.v"


def check(ok, reason):
    if not ok:
        raise ValueError(reason)


def sha(blob):
    return hashlib.sha256(blob).hexdigest()


def checksum(header):
    s = sum(struct.unpack(">10H", header))
    while s > 65535:
        s = (s & 65535)+(s >> 16)
    return (~s) & 65535


def compact(prefix):
    """Preserve the exact Ethernet endpoints and recompute the IPv4 checksum."""
    check(len(prefix) == 50 and prefix[:8] == b"\x55"*7+b"\xd5" and
          prefix[20:24] == b"\x08\x00\x45\x00" and prefix[31] == 17 and
          int.from_bytes(prefix[24:26], "big") == 1468 and not checksum(prefix[22:42]) and
          prefix[42:] == struct.pack(">4H", 52010, 52010, 1448, 0), "not the approved OSC9 prefix")
    p = bytearray(prefix)
    p[24:26] = (1084).to_bytes(2, "big")
    p[46:48] = (1064).to_bytes(2, "big")
    p[32:34] = bytes(2)
    p[32:34] = checksum(p[22:42]).to_bytes(2, "big")
    check(not checksum(p[22:42]), "IPv4 checksum")
    return bytes(p)


def run_path(run):
    check(bool(re.fullmatch(r"osr1_\d{8}_\d{6}_\d{6}_s[123]", run)), "run name")
    root = OUT/run
    check(root.resolve() == root, "linked project")
    return root


def osr1_guard(old):
    """Keep the V17 quiet state machine. Its terminal detector is protocol specific."""
    start = old.index(b"module hdmi_guard_tx(")
    end = old.index(b"endmodule", start)
    body = old[start:end]
    pairs = ((b"if(pos==1494 && terminal)", b"if(pos==1110 && terminal)"),
             (b"52:terminal<=terminal && octet==8'h43;", b"52:terminal<=terminal && octet==8'h52;"),
             (b"53:terminal<=terminal && octet==8'h39;", b"53:terminal<=terminal && octet==8'h31;"))
    for before, after in pairs:
        check(body.count(before) == 1 and after not in body, "unknown V17 quiet boundary")
        body = body.replace(before, after)
    return old[:start] + body + old[end:]


def source(d):
    parent = ROOT/".sim_out/pds_v10"/BASE
    raw = (parent/"assembly.json").read_bytes()
    check(sha(raw) == ID and parent.resolve() == parent, "parent identity")
    prior = json.loads(raw)
    content = {p.name: p.read_bytes() for p in (parent/"src").iterdir()
               if p.is_file() and p.resolve() == p}
    check(len(content) == 64 and {n: sha(b) for n, b in content.items()} == prior["files"],
          "V17 source digest")
    check(content["xyz8_v12.v"] == CLOUD.read_bytes(), "XYZ version")
    old = content[CORE].decode("ascii")
    expr = old.split("PREFIX={")[1].split("};")[0]
    fields = re.findall(r"(\d+)'h([0-9A-Fa-f]+)", expr)
    check([int(i) for i, _ in fields] == [64, 48, 48, 16, 160, 64], "prefix")
    prefix = compact(bytes.fromhex("".join(x for _, x in fields)))
    coefficients = re.findall(r"\.(STEP|ORIGIN_X|ORIGIN_Y|F_B)\((\d+'d\d+)\)", old)
    check([name for name, _ in coefficients] == ["STEP", "ORIGIN_X", "ORIGIN_Y", "F_B"],
          "no bound XYZ calibration")
    params = ", ".join("."+k+"("+v+")" for k, v in coefficients)
    # Bind only at build time, never export an operator's addresses or calibration.
    wrapped = old[old.index("module contest_mac_v9"):old.index("    localparam")]
    wrapped = re.sub(r"output reg ", "output wire ", wrapped)
    wrapped += f"""    osr1_mac_v19 #(.W(W),.H(H),.CAL_ID(CAL_ID),.EPOCH(EPOCH),
        .CALIBRATED(CALIBRATED),.SWAP(SWAP),.PREFIX(400'h{prefix.hex()}),
        {params}) tx(
        clk,rst,start,cert,meta,busy,done,address,sample,en,data);
endmodule
"""
    content[CORE] = wrapped.encode("ascii")
    content[BRIDGE] = osr1_guard(content[BRIDGE])
    content[LANE.name] = LANE.read_bytes()
    content[TOP.name] = TOP.read_bytes()
    header = "depth_profile.vh"
    old_src = (parent/"src").as_posix().encode()
    check(content[header].count(old_src) == 2, "unbound maps")
    content[header] = content[header].replace(old_src, (d/"src").as_posix().encode())
    digests = {n: sha(b) for n, b in content.items()}
    check({k for k in digests if digests[k] != prior["files"].get(k)} ==
          {CORE, header, LANE.name, TOP.name, BRIDGE}, "unexpected source change")
    records = dict(run=d.name, parent=BASE, parent_hash=ID, version=3, stride=5,
                   calibration_epoch=99, receiver_mode="OSR1", raw_pixel_crc_stride=7,
                   quiet_boundary="OSR1-1110/1599",
                   hdl=digests, generator=sha(Path(__file__).read_bytes()), board=False)
    return content, records


def verify(d):
    check(run_path(d.name) == d, "unknown directory")
    content, expected = source(d)
    check(json.loads((d/"assembly.json").read_bytes()) == expected, "assembly record")
    check({p.name: p.read_bytes() for p in (d/"src").iterdir()
           if p.is_file() and p.resolve() == p} == content, "source drift")
    return expected


def stage(seed):
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    d = run_path(f"osr1_{stamp}_s{seed}")
    content, records = source(d)
    (d/"src").mkdir(parents=True, exist_ok=False)
    for n, b in content.items():
        with (d/"src"/n).open("xb") as f:
            f.write(b)
    with (d/"assembly.json").open("x", encoding="ascii") as f:
        json.dump(records, f, sort_keys=True, indent=2)
    verify(d)
    print(d.name)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    g = p.add_mutually_exclusive_group(required=True)
    g.add_argument("--stage", type=int, choices=(1, 2, 3))
    g.add_argument("--verify")
    args = p.parse_args()
    if args.stage:
        stage(args.stage)
    else:
        print("VERIFIED", verify(run_path(args.verify))["run"])
