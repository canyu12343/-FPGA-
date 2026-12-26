"""Differential E99 terminal and fused rectification test, no hardware or archives."""
from collections import Counter
import ctypes as ct
from time import perf_counter_ns
import zlib

from dev_roll import np, require
from test_compact import fixture, vectors, new, w
from geometry_v11.v19 import envelope


def answer(call, *args):
    try:
        return "pass", call(*args)
    except ValueError as e:
        return str(e), None


def fields(original, **kwargs):
    values = dict(zip(w.KEYS, w.CERT.unpack(original), strict=True))
    values.update(kwargs)
    return w.CERT.pack(*(values[k] for k in w.KEYS))


def run():
    device, grid = fixture()
    packets, source, _ = vectors(device, grid, 37, 944000)
    dec = new(device, grid, "OSR2").dec
    base = packets["OSR2"][-1][32:96]
    plan = dec.mapping.plan
    stats = (ct.c_uint32*6)()
    first = np.frombuffer(source, dtype=w.DTYPE).reshape(480, 640)
    ref = (ct.c_uint8*len(source))()
    values = Counter()
    known = [len(dec.packed), plan.size, len(dec.out), 6]

    def check(raw, terminal, counts, cal=1, skew=0):
        x = answer(w.certificate, terminal, raw, cal, skew)
        y = answer(envelope.decode, terminal, counts, cal, skew)
        require(x == y, ("certificate disagreement", x[0], y[0]))
        values[x[0]] += 1

    def fused(lengths=known):
        a, b, c, d = lengths
        return dec.fast.pg_restore_summary(dec.packed, a, plan.ctypes.data, b, dec.out, c, stats, d)

    def old():
        return dec.fast.pg_restore(dec.packed, known[0], plan.ctypes.data, known[1], ref, known[2])

    def install(image):
        body = image.view("u1").reshape(-1, 7)[:, [0, 1, 4, 5, 6]].tobytes()
        ct.memmove(dec.packed, body, len(body))
        require(fused() == old() == 0 and bytes(dec.out) == bytes(ref), "different remap")
        q, conf = image["disp_q"], image["conf"]
        nearest = np.where(w.reliable(q, conf), q, 0)
        j = int(nearest.argmax())
        legal = (q > 0) & (q < 6144)
        counts = [int(np.any((q >= 6144) & (q != 65535))),
                  q.size-int(legal.sum()), q.size-int(np.count_nonzero(nearest)),
                  int(nearest.flat[j]), j % 640, j // 640]
        require(list(stats) == counts, "reduction mismatch")
        return fields(base, **dict(zip(w.KEYS[6:11], counts[1:], strict=True)))

    # Include every Q6 value and every confidence byte. Invalid encodings
    # are checked separately from the two defined empty sentinels.
    for q, conf in ((0,2), (65535,2), (6143,2), (1,18), (6144,2), (65534,2)):
        image = first.copy()
        image["disp_q"].fill(q)
        image["conf"].fill(conf)
        check(image, install(image), stats)
    image = first.copy()
    image["disp_q"] = np.arange(480*640, dtype=np.uint32).reshape(480,640) & 65535
    image["conf"] = np.arange(480*640, dtype=np.uint32).reshape(480,640) & 255
    check(image, install(image), stats)
    image["disp_q"] %= 6144
    image["disp_q"].flat[[4, 870, -1]] = 6143
    image["conf"].flat[[4, 870, -1]] = 2
    check(image, install(image), stats)
    require(list(stats)[3:] == [6143, 4, 0], "first maximum tie")
    require(install(first) == base and bytes(dec.out) == source, "not the expected reference")
    for k in range(4):
        short = list(known)
        short[k] -= 1
        require(fused(short) < 0, "unchecked size")
    bad = plan.copy()
    for at in (0, 1, bad.size-1):
        for address in (639, 640*479, 0xffffff):
            bad.flat[at] = address << 8
            require(dec.fast.pg_restore_summary(dec.packed, known[0], bad.ctypes.data, bad.size,
                    dec.out, known[2], stats, 6) == -2, "unsafe four-tap access")
            bad.flat[at] = plan.flat[at]
    require(fused() == 0, "map did not recover")
    trial = fields(base, status=0xdfff, x0=22, y0=67, x1=639, y1=479, x_mm=-1, y_mm=2, z_mm=900)
    for good in (base, trial):
        for offset in range(8*len(good)):
            bits = bytearray(good)
            bits[offset//8] ^= 1 << (offset%8)
            check(first, bytes(bits), stats)
        for cal in (0, 11):
            for skew in range(-2, 3):
                check(first, good, stats, cal, skew)
    for field in (dict(status=0xe000), dict(status=0x8fff), dict(status=0xc000, x_mm=-5),
                  dict(status=0xd000, z_mm=0), dict(status=0x9000), dict(line_l=15),
                  dict(line_r=1311), dict(line_r=1310), dict(dt_cyc=-1306), dict(dt_cyc=-1307)):
        check(first, fields(base, **field), stats)
    require(len(values) >= 10 and values["pass"], "missing categories")

    # Alternate ordering, same inputs and SHA/CRC checks outside timing.
    def timed(after):
        t = perf_counter_ns()
        if after:
            result = fused()
            blob = bytes(dec.out)
            cert = envelope.decode(base, stats, 1, 0)
        else:
            result = old()
            blob = bytes(ref)
            cert = w.certificate(base, np.frombuffer(blob,w.DTYPE).reshape(480,640), 1, 0)
        crc = zlib.crc32(blob)
        elapsed = (perf_counter_ns()-t)/1e6
        require(result == 0 and blob == source and crc == zlib.crc32(source), "different output")
        return elapsed, cert

    samples = [[], []]
    for k in range(30):
        for branch in (k%2, 1-k%2):
            elapsed, details = timed(branch)
            samples[branch].append(elapsed)
    print("PASS", sum(values.values()), "terminal checks", dict(values))
    print("VGA remap + seven bytes + CRC + certificate only, reference/fused P50 P95 ms",
          np.round(np.percentile(samples, [50,95], axis=1).T,3).tolist())


if __name__ == "__main__":
    run()
