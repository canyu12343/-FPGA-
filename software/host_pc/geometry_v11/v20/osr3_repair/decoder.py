"""Opt-in same-exposure reconstruction in a private OSR3 decoder.

Original packets use the existing push/span methods. The receiver's existing
five-byte taps are enough to reproduce exactly the nine-byte wire pairs in
each missing column. No extra copies or XOR on the ordinary packet path.
No entry point in this module registers hardware or opens a socket.
"""
import ctypes as ct
import math
from time import perf_counter
from zlib import crc32

from ...v19 import osr3_input as live
from . import BLOCKS, COLUMNS, SIZE, EXTRA, PREFIX, CRC, _index, native


class Decoder(live.Decoder):
    def __init__(self, spec, grid, key, *, clock=perf_counter):
        super().__init__(spec, grid, key)
        self._column = native.connect().pg_o3_column
        self._out = (ct.c_uint8*SIZE)()
        self._clock = clock
        self._parity = {}
        self._cancel = False

    def _start(self, seq, skew, now):
        if not super()._start(seq, skew, now):
            return False
        self._cancel = False
        self._parity.clear()
        return True

    def _stop_extra(self, reason):
        self.counts["repair_"+reason] += 1
        self._cancel = True
        self._parity.clear()

    def push(self, packet, addr, now=None):
        if len(packet) != EXTRA or packet[:4] != b'O3P1':
            return super().push(packet, addr, now)
        if addr != live.wire.SOURCE:
            self.counts['foreign'] += 1
            return
        stamp = self._clock() if now is None else now
        if not math.isfinite(stamp):
            self._reject('invalid_clock')
            return
        self.expire(stamp)
        _, seq, col, n = PREFIX.unpack_from(packet)
        if self.current != seq or self._cancel:
            self.counts['repair_unused'] += 1
            return
        if (stamp < self.t0 or n != COLUMNS or col >= n
                or crc32(packet[:-4]) != CRC.unpack_from(packet, EXTRA-4)[0]):
            return self._stop_extra('bad_column')
        if col in self._parity and self._parity[col] != packet:
            return self._stop_extra('conflict')
        self._parity[col] = bytes(packet)
        if not 0 < self.remaining <= len(self._parity):
            return
        # Reordered or burst losses with two holes in one column never
        # justify a guess. Further originals can still finish normally.
        seen = bytes(self.filled)
        holes = []
        pos = seen.find(b'\x00')
        while pos >= 0:
            holes.append(pos)
            pos = seen.find(b'\x00', pos+1)
        columns = {i % COLUMNS for i in holes}
        if (len(holes) != self.remaining or len(columns) != len(holes)
                or not columns.issubset(self._parity)):
            return
        return self._try_columns(holes, seq, stamp)

    def _try_columns(self, holes, seq, stamp):
        generation = self.generation
        pending = []
        terminal = self.terminal or b''
        self.counts['repair_attempts'] += 1
        for i in holes:
            parity = self._parity[i % COLUMNS]
            code = self._column(self.packed, len(self.packed), self.points, len(self.points),
                                self.filled, BLOCKS, self.expected, len(self.expected),
                                terminal, len(terminal), self.crc or 0, i, parity[12:-4],
                                SIZE, self._out, SIZE)
            if code:
                return self._stop_extra('repack')
            packet = bytes(self._out)
            try:
                k, _ = _index(packet, seq, self.profile.calib_id,
                              bool(self.profile.flags & 16), self.skew)
            except ValueError:
                return self._stop_extra('header')
            if k != i:
                return self._stop_extra('ordinal')
            pending.append(packet)
        self._parity.clear()
        self._cancel = True
        # Observe completion after reconstruction. Never transplant an old
        # packet timestamp, start another exposure or renew the deadline.
        result = None
        for packet in pending:
            ready = self._clock()
            if not math.isfinite(ready) or not stamp <= ready <= self.t0+self.timeout:
                return self._stop_extra('late')
            if self.current != seq or self.generation != generation:
                return self._stop_extra('unbound')
            result = super().push(packet, live.wire.SOURCE, ready)
            stamp = ready
        if result is not None:
            self.counts['repair_validated'] += 1
            self.counts['repair_packets'] += len(pending)
        else:
            self.counts['repair_unverified'] += 1
        return result


class FixturePublisher(live.Publisher):
    """Isolated test adapter to the existing queue ABI. Not a board profile."""
    def __init__(self, spec, grid, key, *, clock=perf_counter):
        live.isolated_input.Publish.__init__(self, spec, grid, key)
        self.dec = Decoder(spec, grid, key, clock=clock)
