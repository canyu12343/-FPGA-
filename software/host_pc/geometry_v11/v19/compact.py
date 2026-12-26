"""E99 fast receiver. Pin OSC9, OSR1 or OSR2 per session, never guess a format.

All exposure IDs, metadata, terminal CRCs and XYZ are FPGA observations.
OSR1 and OSR2 omit only the two rectified bytes. Their checksum covers the full
seven-byte image, including both *FPGA* rectified lumas. Rebuild those two
bytes only after receiving all raw taps. Verify every point before release.
"""
import ctypes as ct
import math
import time
import zlib
from collections import Counter
from pathlib import Path

import numpy as np

from geometry_v10 import metric_input_v10 as mi
import udp_contest_v9 as wire
from .. import grid_cache, isolated_input as old, queued_reader
from ..quality import cloud_input as cloud, metric_wire
from ..quality.cloud_profile import CloudWire, SIZE
from . import envelope, gather, queue_epoch


COUNT = 1600
N = 640*480
MODES = {"OSR1": (b"OSR1", 5, 3), "OSC9": (b"OSC9", 7, 2), "OSR2": (b"OSR2", 5, 4)}
if (mi.STRIDE, mi.BATCH, wire.HEADER, wire.PIXELS, SIZE) != (1456, 256, 96, 192, (COUNT-1)*64):
    raise RuntimeError("unsupported frame layout")


class FragmentGaps:
    """Small fixed-size diagnostic on discarded exposures only, never reconstruct data."""
    def __init__(self):
        self.totals = Counter()

    def observe(self, bitmap, remaining, interior):
        c = self.totals
        c["rollovers"] += 1
        if not interior:
            c["boundary"] += 1
            return
        have = np.frombuffer(bitmap, dtype="u1")
        absent = np.flatnonzero(have == 0)
        if len(absent) != remaining or not 0 < remaining < len(have):
            raise RuntimeError("inconsistent fragment map")
        c["interior"] += 1
        c["missing_packets"] += remaining
        c["missing_tail"] += int(not have[-1])
        upper = next(x for x in (1,4,16,32,64,80,128,256,512,len(have)) if remaining<=x)
        c[f"bucket_{upper}"] += 1
        c["bursts"] += 1+int(np.count_nonzero(np.diff(absent) > 1))
        # Counterfactual only: all parity would arrive, one erasure per
        # residue, increased packet rate has no effect. Never credit as RX.
        for stripes in (40,80,160,256):
            if remaining<=stripes and np.max(np.bincount(absent % stripes))==1:
                c[f"ideal_{stripes}"] += 1


class Decoder(mi.MetricDecoder):
    def __init__(self, spec, grid, key, mode):
        if not isinstance(spec, CloudWire) or spec.epoch != 99 or mode not in MODES:
            raise ValueError("E99 and an explicit transport required")
        super().__init__(spec, grid, key)
        magic, self.stride, version = MODES[mode]
        self.mode = mode
        self.blocks = 1280 if mode == "OSR2" else COUNT
        self.side = 80 if mode == "OSR2" else 64
        self.prefix = 32+self.side
        self.pixels = self.stride*(N//self.blocks)
        self.length = self.prefix+self.pixels
        if self.blocks*self.side-64 != SIZE or self.length > 1440:
            raise ValueError("unsupported point or datagram length")
        self.common = magic, self.blocks, 640, 480, spec.calib_id, spec.epoch
        self.tail = ((spec.flags, 6, self.stride, version), (spec.flags|1, 6, self.stride, version))
        self.fast = gather.connect()
        self.xyz = metric_wire.library()
        self.mapping = grid_cache.Plan(grid)
        if self.mapping.digest != key:
            raise ValueError("different Q4 map")
        self.packed = (ct.c_uint8*(N*self.stride))()
        self.points = (ct.c_uint8*SIZE)()
        self.filled = (ct.c_uint8*self.blocks)()
        self.reduction = (ct.c_uint32*6)()
        self.out = (ct.c_uint8*(N*7))() if self.stride == 5 else self.packed
        self.remaining = 0
        self.expected = None
        self.next_index = 0
        self.valid_ms = []
        self.bad_packets = 0
        self.gaps = FragmentGaps()
        self.interior = False
        self._interrupted = False

    def _start(self, seq, skew, now):
        delta = 0
        if self.last is not None:
            delta = (seq-self.last) & 0xffffffff
            if not 0 < delta < 0x80000000:
                self.counts["old"] += 1
                return False
            if delta != 1:
                self.counts["missing"] += delta-1
                self.generation += 1
        if self.current is not None:
            self.gaps.observe(self.filled, self.remaining, self.interior and delta==1)
            self.bad_packets += self.remaining
            self._reject("incomplete")
        self.interior = delta==1 and not self._interrupted
        self._interrupted = False
        self.current = self.last = seq
        self.t0 = self.last_time = now
        self.skew = skew
        self.remaining = self.blocks
        self.next_index = 0
        self.crc = self.terminal = None
        # Reuse the two banks. Bytes are visible only after each block was
        # written exactly once or checked by an identical duplicate.
        ct.memset(self.filled, 0, self.blocks)
        self.expected = wire.HEAD.pack(self.common[0], seq, 0, *self.common[1:], skew, 0, *self.tail[0])
        return True

    def _reject(self, key):
        if key != "incomplete":
            self._interrupted = True
        super()._reject(key)

    def push(self, packet, addr, now=None):
        if now is None:
            now = time.perf_counter()
        if not math.isfinite(now):
            self._reject("invalid_clock")
            return
        self.expire(now)
        if addr != wire.SOURCE:
            self.counts["foreign"] += 1
            return
        if len(packet) != self.length:
            self._reject("size")
            return
        magic, seq, index, count, w, h, cal, epoch, skew, crc, flags, frac, stride, ver = \
            wire.HEAD.unpack_from(packet)
        end = index == self.blocks-1
        if (index >= self.blocks or (magic, count, w, h, cal, epoch) != self.common
                or (flags, frac, stride, ver) != self.tail[end] or abs(skew) > 1 or (not end and crc)):
            self._reject("metadata")
            return
        if self.current != seq and not self._start(seq, skew, now):
            return
        if self.skew != skew:
            self._reject("inconsistent")
            return
        # First packet, last packet, holes, duplicates, reordered and
        # mismatched packets are always examined in the single packet path.
        body = bytes(packet[self.prefix:])
        # On OSR2 the 64-byte certificate and the last *two* XYZ slots
        # share a packet. Neither may be overwritten by a duplicate.
        side = bytes(packet[32:self.prefix])
        dest = ct.addressof(self.packed) + self.pixels*index
        point = ct.addressof(self.points) + index*self.side
        extra = self.side-64
        if self.filled[index]:
            other = (self.terminal+(ct.string_at(point, extra) if extra else b"")
                     if end else ct.string_at(point, self.side))
            if (end and self.crc != crc) or other != side or ct.string_at(dest, self.pixels) != body:
                self._reject("conflict")
            else:
                self.counts["duplicate"] += 1
            return
        ct.memmove(dest, body, self.pixels)
        if end:
            self.crc = crc
            self.terminal = side[:64]
            if extra:
                ct.memmove(point, side[64:], extra)
        else:
            ct.memmove(point, side, self.side)
        self.filled[index] = 1
        self.remaining -= 1
        self.next_index = index + 1
        if self.remaining == 0:
            return self._finish(now)

    def span(self, ptr, n):
        start = self.next_index
        n = min(n, self.blocks-1-start, self.remaining-1)
        if self.current is None or n <= 0 or start <= 0:
            return 0
        # Always leave the completing block for push(), including terminal-first input.
        used = self.fast.pg_span(ptr, n, self.expected, start, self.t0, self.timeout,
                                 self.packed, len(self.packed), self.points, SIZE, self.filled, self.blocks)
        self.next_index += used
        self.remaining -= used
        return used

    def _finish(self, now):
        t0 = time.perf_counter()
        if self.terminal is None or not all(self.filled):
            raise RuntimeError("gather accounting error")
        if self.stride == 5:
            plan = self.mapping.plan
            if self.fast.pg_restore_summary(self.packed, len(self.packed), plan.ctypes.data, plan.size,
                                            self.out, len(self.out), self.reduction, len(self.reduction)):
                raise ValueError("invalid rectification geometry")
        blob = bytes(self.out)
        if zlib.crc32(blob) != self.crc:
            self._reject("crc")
            return
        if self.stride == 7 and self.mapping.check(blob) != 0:
            self._reject("row_fault")
            return
        raw = np.frombuffer(blob, dtype=wire.DTYPE).reshape(480, 640)
        try:
            cert = (envelope.decode(self.terminal, self.reduction, self.profile.calib_id, self.skew)
                    if self.stride == 5 else
                    wire.certificate(self.terminal, raw, self.profile.calib_id, self.skew))
        except ValueError as e:
            self._reject(str(e))
            return
        points = bytes(self.points)
        count = self.xyz.xyz_verify(blob, len(blob), points, len(points), *self.profile.constants)
        if count < 0:
            self._reject("cloud_mismatch")
            return
        if self.last_stamp is not None:
            dt = (cert["tick"]-self.last_stamp) & 0xffffffffffffffff
            if not 0 < dt < 1 << 63:
                self._reject("time_order")
                return
            if dt > int(.090*wire.CLOCK):
                self.generation += 1
                self.counts["capture_gap"] += 1
        seq = self.current
        self.last_stamp = cert["tick"]
        self.last_complete = seq
        self.current = None
        self.validated += 1
        self.counts["complete"] += 1
        if len(self.valid_ms) < 4096:
            self.valid_ms.append((time.perf_counter()-t0)*1000.)
        return dict(frame_id=seq, cfg_epoch=self.profile.epoch, calib_id=self.profile.calib_id,
                    dline=self.skew, flags=self.profile.flags|1, frac=6, width=640, height=480,
                    generation=self.generation, crc32=self.crc, raw=blob, seconds=now, certificate=cert,
                    xyz8=points, xyz_count=count, xyz_crc=zlib.crc32(points),
                    **{k:raw[k] for k in wire.DTYPE.names})


class Publisher(old.Publish):
    def __init__(self, spec, grid, key):
        super().__init__(spec, grid, key)
        self.dec = Decoder(spec, grid, key, self.protocol)

    def accept(self, n):
        if not 0 < n <= mi.BATCH:
            raise ValueError("bad native batch length")
        cur = 0
        while cur < n:
            offset = cur*mi.STRIDE
            if self.dec.current is not None:
                used = self.dec.span(self.address+offset, n-cur)
                if used:
                    self.fast_count += used
                    cur += used
                    continue
            stamp, size, peer = mi.HEADER.unpack_from(self.raw, offset)
            if size > 1440:
                raise ValueError("invalid native size")
            self.ingest(bytes(self.raw[offset+16:offset+16+size]),
                        wire.SOURCE if peer == 1 else None, stamp)
            cur += 1

    def details(self):
        times = self.dec.valid_ms
        return dict(super().details(), format=self.protocol, bytes_per_packet=self.dec.length,
                    holes_at_rollover=self.dec.bad_packets,
                    fragment_gaps=dict(self.dec.gaps.totals),
                    validate_ms_p50_p95_max=(np.percentile(times,[50,95,100]).round(4).tolist()
                                            if times else []))


def publisher(spec, grid, key, reader, mode):
    if mode not in MODES or reader not in queued_reader.PROFILE:
        raise ValueError("unsupported receiver")

    class Locked(Publisher):
        protocol = mode

    if reader == "direct":
        return Locked(spec, grid, key)

    source = queue_epoch.Recoverable if reader == "iocp" else queued_reader.Queued
    class Buffered(source, Locked):
        pass

    rx = Buffered(spec, grid, key, reader)
    if not isinstance(rx.dec, Decoder) or type(rx).accept is not Publisher.accept:
        raise RuntimeError("decoder changed")
    return rx


def versions(reader, mode):
    if mode not in MODES:
        raise ValueError("unknown wire format")
    return dict(cloud.versions(reader), transport=mode, native_gather=gather.version(),
                assembly=gather.digest(Path(__file__)), envelope=gather.digest(Path(envelope.__file__)),
                queue_epoch=gather.digest(Path(queue_epoch.__file__)))
