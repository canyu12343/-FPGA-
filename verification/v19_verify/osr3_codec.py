"""Scalar OSR3/v5 reference. Consumes in-memory UDP payloads, never sockets.

This file does not change a production decoder. Only a complete transaction
whose restored E99 bytes, certificate reductions and all XYZ records agree
can be returned. The Q4 map is supplied by the caller in interleaved L/R order.
"""
from dataclasses import dataclass
import struct
import zlib

W, H = 640, 480
N = W*H
PIXELS, LAST_PIXELS = 288, 192
COUNT = 1067
LAST = COUNT-1
XYZ_SIZE = 12792*8
HEADER = struct.Struct(">4sIHHHHIHhIBBBB")
CERT = struct.Struct(">QiHHIIIIHHHHHHHHiiiI")
POINT = struct.Struct(">BBhhH")
BODY = 128
LENGTH = 1424
MAGIC = b"OSR3"
VERSION = 5
EMPTY = b"\xff"+bytes(7)
NO_TAP = 0xffffffff
MASK36 = (1 << 36)-1


def check(ok, reason):
    if not ok:
        raise ValueError(reason)


def encode_symbol(q, c):
    """Map every legal E98 (Q6, confidence) to exactly one 20-bit word."""
    if not (0 <= c <= 255 and (0 <= q < 6144 or q == 65535)):
        raise ValueError("source_range")
    if c & 1:
        if not 1 <= q < 6144 or c & 0x52 != 0x42:
            raise ValueError("source_axis")
        free = ((c & 0x80) >> 4) | ((c & 0x20) >> 3) | ((c & 0x0c) >> 2)
        return 0xe0000 | (q << 4) | free
    return ((6144 if q == 65535 else q) << 7) | (c >> 1)


def decode_symbol(token):
    if 0 <= token <= 0xc007f:
        q = token >> 7
        return (65535 if q == 6144 else q), (token & 127) << 1
    if 0xe0010 <= token <= 0xf7fff:
        q = (token >> 4) & 8191
        c = 0x43 | ((token & 8) << 4) | ((token & 4) << 3) | ((token & 3) << 2)
        return q, c
    raise ValueError("reserved_symbol")


def _word(raw, p):
    q = raw[p+4] + 256*raw[p+5]
    return raw[p] | (raw[p+1] << 8) | (encode_symbol(q, raw[p+6]) << 16)


def pack_pair(raw, p):
    return (_word(raw, p) | (_word(raw, p+7) << 36)).to_bytes(9, "little")


def unpack_pair(chunk):
    check(len(chunk) == 9, "pair_size")
    value = int.from_bytes(chunk, "little")
    low, high = value & MASK36, value >> 36
    q0, c0 = decode_symbol(low >> 16)
    q1, c1 = decode_symbol(high >> 16)
    return struct.pack("<HHBHHB", low & 65535, q0, c0, high & 65535, q1, c1)


@dataclass(frozen=True)
class Profile:
    cal: int
    swap: bool
    coefficients: tuple
    fb_q6: int

    def __post_init__(self):
        check(0 < self.cal <= 0xffffffff and type(self.swap) is bool, "calibration")
        check(len(self.coefficients) == 4 and min(self.coefficients) > 0 and
              self.fb_q6 > 0, "projection")

    @property
    def flags(self):
        return 14 | (16 if self.swap else 0)


@dataclass(frozen=True)
class Frame:
    seq: int
    skew: int
    raw: bytes
    xyz: bytes
    certificate: bytes


def packets(frame, profile):
    check(len(frame.raw) == N*7 and len(frame.xyz) == XYZ_SIZE and
          len(frame.certificate) == CERT.size, "frame_size")
    check(0 <= frame.seq <= 0xffffffff and -1 <= frame.skew <= 1, "frame_id")
    result = []
    for i in range(COUNT):
        tail = i == LAST
        parcel = bytearray(LENGTH)
        HEADER.pack_into(parcel, 0, MAGIC, frame.seq, i, COUNT, W, H, profile.cal,
                         99, frame.skew, zlib.crc32(frame.raw) if tail else 0,
                         profile.flags | int(tail), 6, 9, VERSION)
        if tail:
            parcel[32:96] = frame.certificate
        else:
            parcel[32:128] = frame.xyz[96*i:96*(i+1)]
        for k in range((LAST_PIXELS if tail else PIXELS)//2):
            start = BODY+9*k
            parcel[start:start+9] = pack_pair(frame.raw, 7*(i*PIXELS+2*k))
        result.append(bytes(parcel))
    return result


def collect(datagrams, profile, expected_seq):
    """The first/last packet may arrive anywhere. No partial result escapes."""
    ordered = [None]*COUNT
    skew = crc = None
    for b in datagrams:
        check(type(b) is bytes and len(b) == LENGTH, "size")
        tag, seq, i, count, w, h, cal, epoch, d, stamp, flags, frac, unit, ver = HEADER.unpack_from(b)
        check((tag, count, w, h, cal, epoch, frac, unit, ver) ==
              (MAGIC, COUNT, W, H, profile.cal, 99, 6, 9, VERSION), "profile")
        check(seq == expected_seq and i < COUNT, "identity")
        check(-1 <= d <= 1 and (skew is None or skew == d), "skew")
        skew = d
        check(flags == profile.flags | (i == LAST), "flags")
        if i == LAST:
            check(not any(b[96:BODY]) and not any(b[BODY+LAST_PIXELS*9//2:]), "tail_padding")
            crc = stamp
        else:
            check(stamp == 0, "premature_crc")
        if ordered[i] is not None:
            check(ordered[i] == b, "conflict")
        ordered[i] = b
    check(None not in ordered and crc is not None, "incomplete")
    return ordered, skew, crc


def _tap(data, position, eye):
    if position == NO_TAP:
        return 0
    base, frac = divmod(position, 256)
    check(0 <= base < N-W-1 and base % W < W-1, "map")
    y, x = divmod(frac, 16)
    p = base*5+eye
    a = (16-x)*data[p] + x*data[p+5]
    p += W*5
    b = (16-x)*data[p] + x*data[p+5]
    return ((16-y)*a+y*b+128)//256


def restore(ordered, plan):
    check(len(plan) == 2*N, "map_size")
    packed = bytearray(N*5)
    p = 0
    for i, block in enumerate(ordered):
        end = BODY+(LAST_PIXELS if i == LAST else PIXELS)*9//2
        for j in range(BODY, end, 9):
            packed[p:p+10] = unpack_pair(block[j:j+9])
            p += 10
    check(p == len(packed), "pixel_count")
    raw = bytearray(N*7)
    for k in range(N):
        a, b = 5*k, 7*k
        raw[b:b+2] = packed[a:a+2]
        raw[b+2] = _tap(packed, plan[2*k], 0)
        raw[b+3] = _tap(packed, plan[2*k+1], 1)
        raw[b+4:b+7] = packed[a+2:a+5]
    return bytes(raw)


def xyz_reference(raw, coefficients):
    """Canonical 24-pixel groups and modulo-192 slot, independent of datagrams."""
    step, ox, oy, fb = coefficients
    cloud = bytearray(XYZ_SIZE)
    for group in range(XYZ_SIZE//8):
        rank = -1
        for offset in (9, 15, 3, 21):
            i = group*24+offset
            j = 7*i+4
            q, c = raw[j]+256*raw[j+1], raw[j+2]
            score = (c & 1)*4 + (c >> 6)
            if 128 <= q < 6144 and c & 0x12 == 2 and score > rank:
                rank, chosen, disp, flags = score, i, q, c
        if rank < 0:
            cloud[8*group:8*group+8] = EMPTY
            continue
        y, x = divmod(chosen, W)
        def rounded(value):
            r = (abs(value)+128*disp)//(256*disp)
            return -r if value < 0 else r
        POINT.pack_into(cloud, group*8, chosen % 192, flags,
                        rounded(step*x-ox), rounded(step*y-oy), rounded(fb))
    return bytes(cloud)


def verify_certificate(raw, cert, profile, skew, previous_tick):
    tick, dt, left, right, loc, alert, missing, excluded, best, bx, by, status, \
        x0, y0, x1, y1, x_mm, y_mm, z_mm, commit = CERT.unpack(cert)
    check(min(left, right) >= 16 and abs(left-right) <= 4 and abs(dt) <= min(left, right)
          and (not skew or dt*skew > 0), "phase")
    check(status & 0x8000 and 0 < loc <= commit and 0 < alert <= commit, "ticks")
    if previous_tick is not None:
        check(0 < (tick-previous_tick) % (1 << 64) < 1 << 63, "time_order")
    ok, failed, found = (bool(status & bit) for bit in (0x4000, 0x2000, 0x1000))
    check(not (ok and failed), "locator")
    if found:
        check(ok and not failed and 0 <= x0 <= x1 < W and 0 <= y0 <= y1 < H
              and z_mm > 0, "box")
    else:
        check(not any((x0, y0, x1, y1, x_mm, y_mm, z_mm)), "stale_box")
    count = trusted = peak = position = 0
    warn, danger = [0]*5, [0]*5
    lo, hi = (profile.fb_q6+1199)//1200, (profile.fb_q6+599)//600
    for i in range(N):
        j = 7*i+4
        q = raw[j]+256*raw[j+1]
        if 0 < q < 6144:
            count += 1
            if raw[j+2] & 0x12 == 2:
                trusted += 1
                if q > peak:
                    peak, position = q, i
                sector = (i % W)//128
                warn[sector] += int(q >= lo)
                danger[sector] += int(q >= hi)
    check((missing, excluded) == (N-count, N-trusted), "point_count")
    check((peak, position % W, position//W) == (best, bx, by), "nearest")
    levels = [2 if b >= 24 else 1 if a >= 24 else 0 for a, b in zip(warn, danger)]
    severity = max(levels)
    if trusted < 4096 and severity != 2:
        severity = 3
    check((status & 4095) == (severity << 10)+sum(v << (2*k) for k, v in enumerate(levels)),
          "sectors")


def receive(datagrams, profile, expected_seq, plan, previous_tick=None):
    ordered, skew, checksum = collect(datagrams, profile, expected_seq)
    raw = restore(ordered, plan)
    check(zlib.crc32(raw) == checksum, "frame_crc")
    cert = ordered[-1][32:96]
    verify_certificate(raw, cert, profile, skew, previous_tick)
    xyz = b"".join(p[32:BODY] for p in ordered[:-1])
    check(xyz == xyz_reference(raw, profile.coefficients), "xyz")
    return Frame(expected_seq, skew, raw, xyz, cert)
