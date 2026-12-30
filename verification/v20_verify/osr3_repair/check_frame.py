"""Original OSR3 scalar decoder as an independent end-to-end check. No network."""
from array import array
import json
from pathlib import Path
import sys
from time import perf_counter_ns

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path[:0] = [str(ROOT/'software'/'host_pc'), str(ROOT/'verification'/'v19_verify')]
import osr3_codec as codec
from geometry_v11.v20 import osr3_repair as fec


def vector():
    profile = codec.Profile(0x53494d35, True,
                            tuple(65536*i for i in (30, 30*315, 30*251, 30*613)), 64*30*613)
    # Interior has identity Q4 taps. Border taps are absent. Every pixel has
    # a legal, trusted, nonconstant disparity in the warning-distance band.
    buf, taps = bytearray(), array('I')
    for i in range(codec.N):
        left = (7*i+11)&255
        right = (5*i+(i >> 13))&255
        q = 1300+i%301
        inside = i%640 != 639 and i//640 != 479
        p = (i << 8) if inside else codec.NO_TAP
        taps.extend((p,p))
        buf.extend((left, right, left if inside else 0, right if inside else 0,
                    q&255, q >> 8, 0x4a))
    raw = bytes(buf)
    status = 0xc000 | (1 << 10) | sum(1 << (2*i) for i in range(5))
    cert = codec.CERT.pack(123456, -380, 1800, 1802, 1230, 555, 0, 0,
                           1600, 300, 0, status, 0, 0, 0, 0, 0, 0, 0, 2345)
    frame = codec.Frame(0xffffffff,-1,raw,codec.xyz_reference(raw,profile.coefficients),cert)
    return frame, profile, taps


def receive(packets, extras, holes, profile, seq):
    # One 125 MHz tick = 8 ns. The receive clock below is a controlled
    # simulation of original launches and trailing repair traffic only.
    first = 1000000000
    period = 2592*8
    group = fec.Window(seq, profile.cal, profile.swap, 1, first, first+25_000_000)
    t = first
    out = []
    t0 = perf_counter_ns()
    for i, packet in enumerate((*packets, *extras)):
        if i not in holes:
            group.add(packet, 1, t)
            if i < fec.BLOCKS:
                out.append(packet)
        t += period
    t1 = perf_counter_ns()
    recovered = group.recover(1, lambda:t)
    t2 = perf_counter_ns()
    codec.check(tuple(sorted(holes)) == recovered.ordinals, "erasure set")
    return out+list(recovered.packets), dict(observe_us=(t1-t0)/1.e3, xor_check_us=(t2-t1)/1.e3,
                                             allocated_pacer_ms=(t-first)/1.e6)


def main():
    frame, profile, taps = vector()
    seq = frame.seq
    data = codec.packets(frame, profile)
    extra = fec.encode(data, seq, profile.cal, profile.swap)
    timings = {}
    for label, lost in (('first', {0}), ('contiguous', set(range(1051, 1067))),
                        ('separated', {0, 3, 533, 1066})):
        repaired, timings[label] = receive(data, extra, lost, profile, seq)
        decoded = codec.receive(repaired, profile, seq, taps, previous_tick=1)
        codec.check(decoded == frame, 'different frame')
    # Two faults can lead to a structurally valid candidate. The final OSR3
    # gate must still reject a conflict in raw pixels, XYZ or the terminal.
    rejected = []
    for i, pos, loss, reason in ((32,128,16,'frame_crc'),(32,38,16,'xyz'),
                                 (1050,44,1066,'phase'), (1050,48,1066,'ticks')):
        corrupt = list(data)
        b = bytearray(data[i])
        b[pos] ^= 1
        corrupt[i] = bytes(b)
        payload, _ = receive(corrupt, extra, {loss}, profile, seq)
        try:
            codec.receive(payload, profile, seq, taps, previous_tick=1)
        except ValueError as exc:
            codec.check(str(exc) == reason, f'wrong rejection {exc} != {reason}')
            rejected.append(reason)
        else:
            raise AssertionError('bad candidate escaped '+reason)
    print(json.dumps(dict(synthetic=True, frame_bytes=len(frame.raw), xyz_bytes=len(frame.xyz),
                          certificate_bytes=len(frame.certificate), controls=timings,
                          rejected=rejected, live=False)))


if __name__ == '__main__':
    main()
