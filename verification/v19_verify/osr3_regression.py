"""One-core, offline OSR3/v5 prototype regression. Synthetic inputs only."""
from datetime import datetime
import hashlib
import json
import os
from pathlib import Path
import random
import shutil
import subprocess
import sys
import zlib

sys.dont_write_bytecode = True
import osr3_codec as codec
from osr3_codec import check

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
OUT = ROOT/".sim_out/v19"
RTL = ROOT/"hardware/pds_board_vga64"
DUT = RTL/"contest_v19/osr3_pack_v19.v"
AXIS = RTL/"contest_v11/axial_support_v11.v"
CRC = RTL/"contest_v9/contest_crc_v9.v"
BENCH = HERE/"osr3_tb.sv"
SELECT = (0, 1, 4, 533, 1065, 1066)
FRAME_ID = 0xffffffff
STAMP = 1234567890
sys.path.insert(0, str(ROOT/"software/host_pc"))
import numpy as np
import udp_contest_v9 as wire
from geometry_v10 import metric_scene_v10 as scene
from geometry_v11 import support_profile
from geometry_v11.quality import cloud_profile


def digest(data):
    return hashlib.sha256(data).hexdigest()


def exhaustive():
    """Check all 2^24 source words and every 20-bit wire word."""
    used = bytearray(1 << 20)
    legal = 0
    for q in range(65536):
        coded = q in range(1, 6144)
        ordinary = coded or q in (0, 65535)
        for c in range(256):
            valid = (ordinary if c % 2 == 0 else
                     coded and bool(c & 64) and not c & 16 and bool(c & 2))
            try:
                symbol = codec.encode_symbol(q, c)
            except ValueError:
                if valid:
                    raise
                continue
            if not valid or used[symbol] or codec.decode_symbol(symbol) != (q, c):
                raise ValueError(f"source collision {q} {c}")
            used[symbol] = 1
            legal += 1
    for symbol, exists in enumerate(used):
        try:
            pair = codec.decode_symbol(symbol)
        except ValueError:
            if exists:
                raise
        else:
            if not exists or codec.encode_symbol(*pair) != symbol:
                raise ValueError(f"uncanonical symbol {symbol}")
    check(legal == 6145*128+6143*16 == 884848, "domain")
    return dict(source_words=1 << 24, legal=legal, illegal=(1 << 24)-legal,
                wire_words=len(used), reserved=len(used)-legal)


def synthetic():
    """Independent vectorised subpixel remap and original E98/E99 oracles."""
    check(wire.HEAD.format == codec.HEADER.format and wire.CERT.format == codec.CERT.format,
          "production layout changed")
    cam = dict(fx=620., fy=620., baseline_mm=30., cx=315., cy=251., d_cx=0.)
    fb = int(round(cam["fx"]*cam["baseline_mm"]*64))
    profile = codec.Profile(0x53494d35, True, cloud_profile.coefficients(cam), fb)
    a = np.zeros((480, 640), dtype=wire.DTYPE)
    y, x = np.indices(a.shape, dtype=np.int32)
    plan = np.empty((480, 640, 2), dtype=np.uint32)
    for eye, key in enumerate(("left", "right")):
        src = (11*x+19*y+(x*y % 127)+eye*(91+3*x)) & 255
        a["raw_"+key] = src
        u, v = x+eye, y+((x+y+eye) % 3 == 0)
        good = (u < 639) & (v < 479) & ((x+7*y+eye) % 193 != 0)
        u, v = np.minimum(u, 638), np.minimum(v, 478)
        dx, dy = (3*x+7*y+eye) % 16, (9*x+y+5*eye) % 16
        plan[:, :, eye] = np.where(good, (v*640+u)*256+dy*16+dx, -1).astype(np.uint32)
        total = (src[v, u]*(16-dx)*(16-dy) + src[v, u+1]*dx*(16-dy) +
                 src[v+1, u]*(16-dx)*dy + src[v+1, u+1]*dx*dy)
        a[key] = np.where(good, (total+128)//256, 0)
    q, c = a["disp_q"], a["conf"]
    q[:] = 128 + (x//52)*381+(y//42)*61
    q[10:30, 50:98] = 65535
    q[33:45, 80:132] = 0
    q[0, 0] = q[-1, -1] = 6143
    c[:] = 0x42 | ((x*11+y*7) & 0xac)
    c[(x+3*y) % 37 == 1] |= 16
    c[64:72] = 2
    c[(q == 65535) | (q == 0)] = 0
    # Make final canonical probe group valid, with a first-wins tie.
    q[-1, -216:-192] = 800
    c[-1, -216:-192] = 0xc2
    c[:] |= support_profile.reference(q, c).astype(np.uint8)
    count = support_profile.verify_support(q, c)
    check(0 < count < codec.N, "insufficient axis variation")
    xyz = cloud_profile.reference(q, c, profile.coefficients).tobytes()
    points = cloud_profile.validate(xyz, q, c, profile.coefficients)
    check(0 < points < 12792 and xyz[-8:] != codec.EMPTY, "missing XYZ boundary cases")
    active = (q > 0) & (q < 6144)
    trusted = wire.reliable(q, c)
    peak = int((q*trusted).argmax())
    alert, sectors = scene.sectors(q, c, {"FB_MM_Q4": fb})
    status = 0xc000 | alert << 10 | sum(int(level) << (2*k) for k, level in enumerate(sectors))
    cert = wire.CERT.pack(STAMP, -277, 1306, 1306, 649151, 599192, int((~active).sum()),
                          int((~trusted).sum()), int(q.flat[peak]), peak % 640, peak//640, status,
                          0, 0, 0, 0, 0, 0, 0, 649705)
    proof = wire.certificate(cert, a, profile.cal, -1)
    check(proof["sectors"] == sectors and proof["global_alert"] == alert, "certificate oracle")
    frame = codec.Frame(FRAME_ID, -1, a.tobytes(), xyz, cert)
    return frame, profile, memoryview(plan).cast("B").cast("I"), count, points


def fixtures(path, frame, packets):
    pairs, side = [], []
    for i in SELECT:
        for j in range(144):
            off = 7*(i*288+j*2)
            pair = frame.raw[off:off+14]
            # Poison unused final RAM addresses. They must not be read.
            pairs.append((pair or b"\xff"*14)[::-1].hex())
        side.append((frame.xyz[i*96:(i+1)*96] or b"\xa5"*96).hex())
    data = {"pairs.hex": pairs, "side.hex": side,
            "indices.hex": [f"{i:04x}" for i in SELECT],
            "terminal.hex": [(packets[-1][24:28]+frame.certificate).hex()]}
    for key, values in data.items():
        with (path/key).open("x", encoding="ascii", newline="\n") as stream:
            stream.write("\n".join(values)+"\n")


def rtl_test(path, frame, packets):
    fixtures(path, frame, packets)
    env = os.environ.copy()
    root = os.getenv("PG200_OSS", "D:/cerc01/oss-cad-suite" if os.name == "nt" else "")
    if root:
        env["PATH"] = os.pathsep.join((str(Path(root)/"bin"), str(Path(root)/"lib"), env["PATH"]))
    for key in ("TMP", "TEMP", "TMPDIR"):
        env[key] = str(path)
    def invoke(program, *args):
        binary = shutil.which(program, path=env["PATH"])
        check(binary, "missing "+program)
        result = subprocess.run([binary, *args], cwd=path, env=env, capture_output=True,
                                timeout=60, text=True)
        check(result.returncode == 0 and not result.stderr.strip(),
              (result.stdout+result.stderr)[-1600:])
        return result.stdout
    log = invoke("iverilog", "-g2012", "-Wall", "-Wno-timescale", "-s", "osr3_tb",
                 "-o", "prototype.vvp", BENCH, DUT, AXIS, CRC)
    check(not log.strip(), log)
    lines = invoke("vvp", "prototype.vvp").splitlines()
    sub = bytearray()
    for n in range(800):
        y, x = divmod(n, 40)
        c = 0x42 | (n & 1) << 7 | (n & 2) << 4 | (n & 12)
        c |= int(4 <= x < 36 and 4 <= y < 16)
        sub.extend(n.to_bytes(2, "little")+bytes((254, 202, 0, 2, c)))
    axis_crc = zlib.crc32(sub)
    check(lines[:3] == ["SYMBOLS 68096 12", f"AXIS 800 384 {axis_crc:08x}", "FAULTS 10"],
          str(lines[:3])[:150])
    check(len(lines) >= 10 and lines[9] == "PASS OSR3", "RTL completion")
    for i, line in zip(SELECT, lines[3:9], strict=True):
        tag, num, body = line.split()
        check(tag == "WIRE" and int(num) == i and bytes.fromhex(body) == packets[i],
              "UDP payload mismatch "+str(i))
    return dict(source_vectors=68096, reserved_boundaries=12, control_failures=10,
                e98_pixels=800, e98_axis=384, production_crc32=axis_crc,
                udp_ordinals=list(SELECT), compared_bytes=len(SELECT)*codec.LENGTH)


def protocol(frame, profile, plan, datagrams):
    check(len(datagrams) == 1067 and all(len(d) == 1424 for d in datagrams), "length")
    def receive(packets, mapping=plan):
        return codec.receive(packets, profile, frame.seq, mapping, previous_tick=STAMP-642513)
    def collect(packets):
        return codec.collect(packets, profile, frame.seq)
    check(receive(datagrams) == frame, "full VGA round trip")
    order = list(range(1066))
    random.Random(1199).shuffle(order)
    reordered = [datagrams[-1], *(datagrams[i] for i in order), datagrams[6], datagrams[-1]]
    check(receive(reordered) == frame, "terminal-first or repeated block")
    failures = {}
    def expect(name, expected, function, *args):
        try:
            function(*args)
        except ValueError as error:
            check(str(error) == expected, f"{name} rejected for {error}")
            failures[name] = expected
            return
        raise ValueError("accepted fault "+name)
    def flip(i, offset):
        values = datagrams.copy()
        item = bytearray(values[i])
        item[offset] ^= 1
        values[i] = bytes(item)
        return values
    for i in (0, 498, 1065, 1066):
        expect("missing_"+str(i), "incomplete", collect, datagrams[:i]+datagrams[i+1:])
    expect("empty", "incomplete", collect, [])
    expect("burst", "incomplete", collect, datagrams[:201]+datagrams[552:])
    for offset in (0, 10, 12, 14, 16, 20, 29, 30, 31):
        expect("metadata_"+str(offset), "profile", collect, flip(7, offset))
    for name, pos, off, reason in (("mixed_frame", 2, 4, "identity"),
                                 ("mixed_skew", 2, 23, "skew"),
                                 ("early_crc", 2, 24, "premature_crc"),
                                 ("early_end", 2, 28, "flags"),
                                 ("end_flag", -1, 28, "flags"),
                                 ("end_header_padding", -1, 96, "tail_padding"),
                                 ("end_payload_padding", -1, 992, "tail_padding"),
                                 ("end_last_byte", -1, 1423, "tail_padding")):
        expect(name, reason, collect, flip(pos, off))
    for i in (0, 1065, 1066):
        expect("conflict_"+str(i), "conflict", collect, datagrams+[flip(i, 128)[i]])
    expect("duplicate_tail_cert", "conflict", collect, datagrams+[flip(-1, 50)[-1]])
    expect("duplicate_xyz", "conflict", collect, datagrams+[flip(48, 32)[48]])
    expect("short", "size", collect, [datagrams[0][:-1]])
    expect("long", "size", collect, [datagrams[-1]+b"\x00"])
    expect("old_protocol", "profile", collect, [b"OSR2"+datagrams[0][4:]])
    expect("wrong_index", "identity", collect, [datagrams[0][:8]+b"\xff\xff"+datagrams[0][10:]])
    for k, symbol in enumerate((0xc0080, 0xdffff, 0xe0000, 0xe000f, 0xf8000, 0xfffff)):
        bad = datagrams.copy()
        b = bytearray(bad[0])
        shift = 16+36*(k % 2)
        value = int.from_bytes(b[128:137], "little")
        b[128:137] = ((value & ~(0xfffff << shift)) | symbol << shift).to_bytes(9, "little")
        bad[0] = bytes(b)
        expect("symbol_"+hex(symbol), "reserved_symbol", receive, bad)
    for name, i, off, reason in (("tail_crc", -1, 24, "frame_crc"),
                                 ("first_raw", 0, 128, "frame_crc"),
                                 ("last_pair", -1, 983, "frame_crc"),
                                 ("coverage", -1, 56, "point_count"),
                                 ("last_xyz", -2, 127, "xyz")):
        expect(name, reason, receive, flip(i, off))
    bad = datagrams.copy()
    a, b = bad[0], bad[-2]
    check(a[32:128] != b[32:128], "insufficient XYZ contrast")
    bad[0] = a[:32]+b[32:128]+a[128:]
    bad[-2] = b[:32]+a[32:128]+b[128:]
    expect("xyz_permutation", "xyz", receive, bad)
    expect("stale_tick", "time_order", codec.verify_certificate, frame.raw, frame.certificate,
           profile, frame.skew, STAMP)
    expect("map_oob", "map", codec._tap, bytes(8), (codec.N-641)*256, 0)
    expect("invalid_eye_tap", "map", codec._tap, bytes(8), 639*256, 0)
    expect("symbol_overflow", "reserved_symbol", codec.decode_symbol, 1 << 20)
    expect("source_underflow", "source_range", codec.encode_symbol, -1, 0)
    expect("confidence_overflow", "source_range", codec.encode_symbol, 1, 256)
    return dict(accepted=2, rejected=len(failures), reasons=failures,
                bytes_per_payload=1424, datagrams=1067, raw7_bytes=len(frame.raw),
                crc32=zlib.crc32(frame.raw), xyz_bytes=len(frame.xyz), xyz_sha256=digest(frame.xyz),
                certificate_sha256=digest(frame.certificate), payload_sha256=digest(b"".join(datagrams)))


def main():
    check(OUT.is_dir() and OUT.resolve() == OUT, "unexpected output path")
    location = OUT/("osr3_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
    location.mkdir()
    check(location.resolve().parent == OUT, "unexpected prototype directory")
    sources = (Path(__file__).resolve(), Path(codec.__file__), BENCH, DUT, AXIS, CRC,
               Path(wire.__file__), Path(scene.__file__), Path(cloud_profile.__file__),
               Path(support_profile.__file__))
    def fingerprints():
        return {p.name: digest(p.read_bytes()) for p in sources}
    receipt = dict(synthetic=True, installed=False, hardware=False, measured_rate=False,
                   sources=fingerprints())
    try:
        frame, profile, plan, axes, points = synthetic()
        data = codec.packets(frame, profile)
        receipt.update(axes=axes, valid_xyz=points, rtl=rtl_test(location, frame, data))
        print("PASS RTL packets and E98 input", flush=True)
        receipt["encoding"] = exhaustive()
        print("PASS all source and wire words", flush=True)
        receipt["protocol"] = protocol(frame, profile, plan, data)
        check(receipt["sources"] == fingerprints(), "source drift during test")
        with (location/"report.json").open("x", encoding="utf8", newline="\n") as stream:
            json.dump(receipt, stream, sort_keys=True, indent=2)
            stream.write("\n")
        check(json.loads((location/"report.json").read_bytes()) == receipt, "receipt mismatch")
        print("PASS OSR3", location.name, "rejected", receipt["protocol"]["rejected"])
    finally:
        # Only this invocation's five synthetic inputs/binary in its new directory.
        for key in ("pairs.hex", "side.hex", "indices.hex", "terminal.hex", "prototype.vvp"):
            p = location/key
            check(p.resolve().parent == location, "unexpected temporary path")
            p.unlink(missing_ok=True)
        if not any(location.iterdir()):
            location.rmdir()


if __name__ == "__main__":
    main()
