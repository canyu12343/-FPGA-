"""Offline packet proof: nonzero Q4 taps, no hardware, files, or network."""
import ctypes as c
from hashlib import sha256
from types import SimpleNamespace
import time
import zlib

from dev_roll import np, require
from geometry_v11.v19 import compact
from geometry_v11.quality import cloud_input, cloud_profile
from hallway_replay import indices, linear
from test_xyz_receiver import sample, submit, replace
from test_xyz_slots import Local
import udp_contest_v9 as w


def fixture():
    # Synthetic non-separable subpixel maps. No calibration or station needed.
    y, x = np.mgrid[:31, :41]
    grid = np.stack((x*256+y-12, y*256+x-22,
                     x*256+14-y, y*256+16-x), -1).astype("<i2").tobytes()
    cam = dict(fx=620., fy=620., baseline_mm=30., cx=315., cy=251., d_cx=0.)
    cfg = cloud_profile.CloudWire(calib_id=0x72656164, epoch=99,
                                  constants=cloud_profile.coefficients(cam))
    return SimpleNamespace(wire=cfg), grid


def encode(raw, grid, seq, tick, geom, only=None):
    q = raw["disp_q"]
    yes = (q > 0) & (q < 6144)
    trusted = w.reliable(q, raw["conf"])
    best = np.argmax(q*trusted)
    data = raw.tobytes()
    crc = zlib.crc32(data)
    points = cloud_profile.reference(q, raw["conf"], geom.wire.constants).tobytes()
    cert = w.CERT.pack(tick, 1, 1306, 1306, 623000, 600000, int((~yes).sum()),
                       int((~trusted).sum()), int((q*trusted).ravel()[best]), best%640, best//640,
                       0xc000, 0, 0, 0, 0, 0, 0, 0, 640000)
    body = raw.view("u1").reshape(-1,7)[:,[0,1,4,5,6]].tobytes()
    def packets(mode):
        tag, stride, ver = compact.MODES[mode]
        tokens, samples, side = (1280,240,80) if mode == "OSR2" else (1600,192,64)
        width = samples*stride
        pixels = data if stride == 7 else body
        for i in range(tokens):
            end = i == tokens-1
            header = w.HEAD.pack(tag, seq, i, tokens, 640, 480, geom.wire.calib_id, geom.wire.epoch,
                                 0, crc if end else 0, geom.wire.flags|end, 6, stride, ver)
            yield header+(cert if end else b"")+points[i*side:(i+1)*side]+pixels[i*width:(i+1)*width]
    return {k:list(packets(k)) for k in compact.MODES if only is None or k==only}, data, points


def vectors(geom, grid, seq, tick):
    _, base, _ = sample(geom, seq)
    array = np.frombuffer(base, w.DTYPE).reshape(480,640).copy()
    # Both terminal XYZ slots must be valid and exposure-specific. Random
    # invalid slots share the exact same FF 00 00... sentinel across frames.
    for name, value in (("disp_q", 900+seq%300), ("conf", 3)):
        array.reshape(-1)[name][-240:-192] = value
    rng = np.random.default_rng(seq)
    for side, (valid, mapping) in zip(("left", "right"), indices(grid), strict=True):
        eye = array["raw_"+side]
        eye[:] = rng.integers(0, 256, eye.shape, np.uint8)
        array[side] = np.where(valid, linear(eye, *mapping), 0)
    return encode(array, grid, seq, tick, geom)


def new(geom, grid, mode, reader="direct"):
    rx = compact.publisher(geom.wire, grid, sha256(grid).hexdigest(), reader, mode)
    rx.delivery = cloud_input.Delivery((c.c_uint8*cloud_input.LENGTH)(), Local())
    return rx


def run():
    geom, grid = fixture()
    first, a, points = vectors(geom, grid, 20, 900000)
    follow, b, xyz = vectors(geom, grid, 21, 1542513)
    rng = np.random.default_rng(79641)
    ok = bad = 0
    for mode in compact.MODES:
        data = first[mode]
        for reader in ("direct", "wide", "iocp"):
            rx = new(geom, grid, mode, reader)
            submit(rx, data, 2., step=256)
            require(rx.fast_count == len(data)-2 and rx.dec.validated == 1, "short gather")
            require(rx.ring[-1]["raw"] == a and rx.ring[-1]["xyz8"] == points, "quantization mismatch")
            require(rx.ring[-1]["crc32"] == zlib.crc32(a), "CRC mismatch")
            ok += 1
        for case in ("reorder", "last_first", "duplicate", "foreign", "single", "holes"):
            rx = new(geom, grid, mode)
            pieces = data.copy()
            if case == "reorder":
                rng.shuffle(pieces)
            if case == "last_first":
                pieces.insert(0, pieces.pop())
            if case == "foreign":
                submit(rx, [replace(data[0],128)], 2., peer=0)
            if case == "duplicate":
                pieces.insert(805, pieces[728])
            if case == "holes":
                pieces[4], pieces[-198] = pieces[-198], pieces[4]
            submit(rx, pieces, 3., step=1 if case == "single" else 117)
            require(rx.dec.validated == 1 and rx.ring[-1]["raw"] == a and
                    rx.ring[-1]["xyz8"] == points, mode+" "+case)
            ok += 1
        cases = ["byte_"+str(i) for i in (0, 7, 9, 10, 12, 16, 20, 22, 24, 28, 29, 30, 31, 32, 95,
                                             96, 97, 98, 99, 100, len(data[0])-1)]
        if mode == "OSR2":
            cases.extend(["end_xyz","end_duplicate","end_earlier","end_bad_length"])
        for case in cases+["missing","short","crc","bad_cert","mixed","conflict","cross","timeout","swapped"]:
            rx = new(geom, grid, mode, "iocp")
            pieces = data.copy()
            if case.startswith("byte_"):
                i = int(case.split("_")[1])
                # Sequence corruption can force an entire following ID stale.
                pieces[387] = replace(pieces[387], i)
            elif case == "missing":
                pieces.pop(381)
            elif case == "short":
                pieces[381] = pieces[381][:-1]
            elif case == "bad_cert":
                pieces[-1] = replace(pieces[-1], 56)
            elif case == "end_xyz":
                pieces[-1] = replace(pieces[-1], 111)
            elif case == "end_duplicate":
                pieces.insert(0,pieces.pop())
                pieces.insert(1,replace(pieces[0],96))
            elif case == "end_earlier":
                require(pieces[-1][96:112] != follow[mode][-1][96:112], "degenerate XYZ swap")
                pieces[-1] = pieces[-1][:96]+follow[mode][-1][96:112]+pieces[-1][112:]
            elif case == "end_bad_length":
                pieces[-1] = pieces[-1][:96]+pieces[-1][112:]
            elif case == "crc":
                pieces[-1] = replace(pieces[-1], 26)
            elif case == "mixed":
                pieces[381] = first["OSR1" if mode=="OSC9" else "OSC9"][381]
            elif case == "conflict":
                pieces.insert(382, replace(pieces[381], 73))
            elif case == "cross":
                pieces[381] = pieces[381][:96]+follow[mode][381][96:]
            elif case == "swapped":
                pieces[381] = pieces[381][:32]+follow[mode][381][32:96]+pieces[381][96:]
            elif case == "timeout":
                submit(rx, pieces[:100], 2.)
                pieces = pieces[100:]
            submit(rx, pieces, 2.18)
            require(not rx.dec.validated and not rx.ring, mode+" accepted "+case)
            submit(rx, follow[mode], 3.0 if case=="byte_7" else 2.24, step=245)
            require(rx.dec.validated == 1 and rx.ring[-1]["raw"] == b and rx.ring[-1]["xyz8"] == xyz
                    and rx.ring[-1]["generation"] > 0, mode+" failed recovery "+case)
            bad += 1
        # A second exposure with a valid transport CRC but a stale hardware tick must fail.
        rx = new(geom, grid, mode)
        submit(rx, data, 5.)
        repeated = follow[mode].copy()
        repeated[-1] = repeated[-1][:32]+data[-1][32:40]+repeated[-1][40:]
        submit(rx, repeated, 5.04)
        require(rx.dec.counts["time_order"] == 1 and rx.dec.validated == 1 and not rx.ring,
                "duplicate exposure accepted")
        bad += 1
    # Deliberately supply the wrong map with a matching local digest.
    other = replace(grid, 1156, 8)
    rx = new(geom, other, "OSR1")
    submit(rx, first["OSR1"], 5.)
    require(rx.dec.counts["crc"] == 1 and not rx.dec.validated, "wrong Q4 map accepted")
    print("PASS", ok, "positive,", bad+1, "negative tests. OSC9+OSR1+OSR2, byte-exact images/Q6/XYZ.")


if __name__ == "__main__":
    run()
