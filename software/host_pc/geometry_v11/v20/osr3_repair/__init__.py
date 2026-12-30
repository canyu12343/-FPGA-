"""One-exposure OSR3 erasure experiment. No sockets, live selection or certification.

Keep feeding received original packets to the existing decoder, with their actual
timestamps. Supply only newly reconstructed datagrams at the real time they
become available. Never replay the originals or change the initial time limit.
The existing receiver retains full authority over an exposure.
"""
from dataclasses import dataclass
from struct import Struct
from zlib import crc32

BLOCKS, COLUMNS, SIZE = 1067, 16, 1424
DATA = Struct(">4sIHHHHIHhIBBBB")
PREFIX = Struct(">4sIHH")
CRC = Struct(">I")
EXTRA = PREFIX.size + SIZE + CRC.size
assert EXTRA == 1440


def _require(ok, why):
    if not ok:
        raise ValueError(why)


def _uint(v, bits):
    return type(v) is int and 0 <= v < (1 << bits)


def _parity(words):
    # Use integer XOR on the entire bit string including all padding.
    mask = 0
    for p in words:
        mask ^= int.from_bytes(p, 'little')
    return mask.to_bytes(SIZE, 'little')


def _index(data, seq, calibration, swap, expected_skew=None):
    _require(type(data) is bytes and len(data) == SIZE, 'body_size')
    tag, fid, i, count, w, h, cal, epoch, skew, checksum, flags, frac, step, version = DATA.unpack_from(data)
    tail = i == BLOCKS - 1
    _require(tag == b'OSR3' and fid == seq and i < BLOCKS and count == BLOCKS
             and (w, h, epoch) == (640, 480, 99) and cal == calibration
             and -1 <= skew <= 1 and (expected_skew is None or skew == expected_skew)
             and flags == (14 | (int(swap) << 4) | int(tail))
             and (frac, step, version) == (6, 9, 5), 'identity')
    _require(tail or checksum == 0, 'early_crc')
    _require(not tail or (not any(data[96:128]) and not any(data[992:])), 'padding')
    return i, skew


def encode(originals, seq, calibration, swap):
    """Offline reference. Call only after upstream frame completion.
    Checks transport headers, not the certificate or Q6 contents.
    """
    _require(_uint(seq, 32) and _uint(calibration, 32) and calibration
             and type(swap) is bool and type(originals) in (list, tuple)
             and len(originals) == BLOCKS, 'bad_source')
    skew = None
    for i, packet in enumerate(originals):
        k, skew = _index(packet, seq, calibration, swap, skew)
        _require(i == k, 'wrong_packet_order')
    out = []
    for col in range(COLUMNS):
        payload = PREFIX.pack(b'O3P1', seq, col, COLUMNS) + _parity(originals[col::COLUMNS])
        out.append(payload + CRC.pack(crc32(payload)))
    return tuple(out)


@dataclass(frozen=True)
class Recovery:
    """Untrusted UDP bytes only. Must still pass OSR3/E99 validation."""
    sequence: int
    first_ns: int
    ready_ns: int
    ordinals: tuple
    packets: tuple


class Window:
    """A single, owner-bound, one-shot erasure buffer.

    The caller checks the UDP source, sequence, receive generation, time limit
    and immutable calibration. Never wait for parity on a healthy frame.
    """

    def __init__(self, sequence, calibration, swap, owner, first_ns, deadline_ns):
        _require(_uint(sequence, 32) and _uint(calibration, 32) and calibration
                 and type(swap) is bool and _uint(owner, 64) and _uint(first_ns, 64)
                 and _uint(deadline_ns, 64) and 0 < deadline_ns-first_ns <= 650_000_000,
                 'bad_window')
        self.sequence, self.calibration, self.swap = sequence, calibration, swap
        self.owner = owner
        self.first = self.last = first_ns
        self.deadline = deadline_ns
        self.skew = None
        self.closed = False
        self.data = [None]*BLOCKS
        self.extra = [None]*COLUMNS
        self.remaining = BLOCKS
        self.duplicates = 0

    def close(self):
        self.closed = True
        self.data.clear()
        self.extra.clear()

    def _advance(self, owner, now_ns):
        _require(not self.closed, 'spent')
        _require(_uint(owner, 64) and owner == self.owner, 'different_owner')
        _require(_uint(now_ns, 64) and self.last <= now_ns <= self.deadline, 'stale')
        self.last = now_ns

    def add(self, packet, owner, arrived_ns):
        """Observe an immutable copy before the capture ring slot expires."""
        try:
            self._advance(owner, arrived_ns)
            _require(type(packet) is bytes, 'immutable')
            if len(packet) == SIZE:
                table = self.data
                i, self.skew = _index(packet, self.sequence, self.calibration, self.swap, self.skew)
            elif len(packet) == EXTRA:
                table = self.extra
                tag, fid, i, count = PREFIX.unpack_from(packet)
                _require(tag == b'O3P1' and fid == self.sequence and i < COLUMNS
                         and count == COLUMNS, 'bad_column')
                _require(crc32(packet[:-4]) == CRC.unpack_from(packet, EXTRA-4)[0], 'column_crc')
            else:
                raise ValueError('unknown_size')
            if table[i] is not None:
                _require(table[i] == packet, 'conflict')
                self.duplicates += 1
                return
            table[i] = packet
            if table is self.data:
                self.remaining -= 1
        except Exception:
            self.close()
            raise

    def recover(self, owner, clock_ns):
        """One attempt. Stamp readiness after the work using the receiver's clock."""
        try:
            self._advance(owner, clock_ns())
            _require(self.remaining <= COLUMNS, 'too_many_holes')
            holes = tuple(i for i, val in enumerate(self.data) if val is None)
            _require(len(holes) == self.remaining and self.skew is not None, 'count_mismatch')
            active = {i % COLUMNS for i in holes}
            _require(len(active) == len(holes), 'collision')
            completed = []
            # A received column for intact packets must also agree.
            for col, packet in enumerate(self.extra):
                if col not in active and packet is not None:
                    _require(_parity(self.data[col::COLUMNS]) == packet[12:-4], 'unexpected_syndrome')
            for i in holes:
                col = i % COLUMNS
                p = self.extra[col]
                _require(p is not None, 'missing_column')
                row = self.data[col::COLUMNS]
                row[i//COLUMNS] = p[12:-4]
                candidate = _parity(row)
                k, _ = _index(candidate, self.sequence, self.calibration, self.swap, self.skew)
                _require(k == i, 'repaired_ordinal')
                completed.append(candidate)
            self._advance(owner, clock_ns())
            return Recovery(self.sequence, self.first, self.last, holes, tuple(completed))
        finally:
            self.close()
