"""Send the actual synthetic RGMII preamble-to-FCS test streams to the V19 receiver."""
import argparse
from itertools import groupby
import re
import struct
import zlib

from dev_roll import OUT, require
from test_compact import new
from geometry_v10 import metric_input_v10 as mi
from qualify_legacy import camera, board
from geometry_v11.quality.cloud_profile import validate


def frames(path, mode):
    stream = (path/"packets.bin").read_bytes()
    length = {"OSR1": 1110, "OSR2": 1366}[mode]
    require(len(stream) % length == 0, "partial RGMII frame")
    for i in range(0, len(stream), length):
        p = stream[i:i+length]
        require(p[:8] == b"\x55"*7+b"\xd5" and p[50:54] == mode.encode()
                and zlib.crc32(p[8:-4]) == int.from_bytes(p[-4:], "little"), "bad MAC frame")
        yield p[50:-4]


def run(run):
    require(re.fullmatch(r"(?:osr[12]|osr2_guard42)_\d{8}_\d{6}_\d{6}_s[123]", run), "run")
    mode = run[:4].upper()
    if run.startswith("osr2_guard42_"):
        from board19_osr2_guard_pins import run_path, home
        root = home(run_path(run))
    else:
        root = OUT/(("board19_pins_" if mode == "OSR1" else "board19_osr2_pins_")+run[5:])
    require(root.resolve(strict=True) == root, "not the routed simulator")
    _, geom, grid = camera(*board.address())
    accepted = sent = 0
    for case in range(8):
        path = root/str(case)
        trace = (path/"trace.txt").read_text().splitlines()
        good = [int(line.split()[1]) for line in trace if line.startswith("FRAME ")]
        require(good and any(line.startswith("TOTAL ") for line in trace), "unfinished simulation")
        rx = new(geom, grid, mode, ("wide","iocp","direct")[case%3])
        actual = []
        total = 0
        # Synthetic packet times only drive expiry. Timing is never a performance claim.
        for j, (seq, batch) in enumerate(groupby(frames(path, mode), lambda packet: packet[4:8])):
            block = list(batch)
            for i in range(0, len(block), 239):
                chunk = block[i:i+239]
                for k, packet in enumerate(chunk):
                    pos = k*mi.STRIDE
                    mi.HEADER.pack_into(rx.raw, pos, 1.+.024*j+.000011*(i+k), len(packet), 1)
                    rx.raw[pos+16:pos+16+len(packet)] = packet
                old = rx.dec.validated
                rx.accept(len(chunk))
                if rx.dec.validated != old:
                    f = rx.ring[-1]
                    require(struct.unpack(">I", seq)[0] == f["frame_id"], "different exposure")
                    require(validate(f["xyz8"], f["disp_q"], f["conf"], geom.wire.constants)
                            == f["xyz_count"], "different native XYZ")
                    actual.append(f["frame_id"])
                total += len(chunk)
        require(actual == good and rx.dec.validated == len(good) and rx.delivery.relay_loss == 0,
                f"case {case} published {actual}, expected {good}. Counters {rx.dec.counts}")
        sent += total
        accepted += len(actual)
        print(case, total, actual, dict(rx.dec.counts))
    print("PASS synthetic routed inputs:", sent, "packets,", accepted, "intact exposures,", accepted*12792,
          "hardware XYZ slots, no canceled frame accepted")


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("run")
    run(p.parse_args().run)
