"""A bounded, synthetic source. The timed paths differ only in storage encoding."""
from contextlib import contextmanager
from dataclasses import dataclass
import shutil
from tempfile import TemporaryFile
from time import perf_counter_ns as clock
from zlib import crc32

from limits import HERE, MIB, check, cycles, need
from live_codec import BLOCK, SHAPE, equal, np, sha, wire
import zstandard as zstd

COUNT = 8
MAX_BLOCK = BLOCK + 65536
MAX_BYTES = COUNT * (BLOCK + MAX_BLOCK)
KINDS = ("steps", "stripes", "mixed", "noise")


@dataclass(frozen=True)
class Row:
    seq: int
    kind: str
    native_sha: bytes
    native_crc: int
    live_sha: bytes
    live_crc: int
    invalid: int
    excluded: int
    packed_size: int
    packed_sha: bytes


def image(seq):
    """Two independent instances of four entropy patterns. No external input."""
    need(1 <= seq <= COUNT, "sequence")
    kind = (seq - 1) % len(KINDS)
    rng = np.random.Generator(np.random.PCG64(704001 + seq))
    f = np.empty(SHAPE, wire.DTYPE)
    x = np.arange(SHAPE[1], dtype=np.uint16)
    f["raw_left"] = (x + seq * 7) % 256
    f["raw_right"] = (x + 120 + seq * 9) % 256
    f["right"] = (x + 13 * seq) % 256
    f["left"] = ((x // 24 + seq) % 16) * 17
    f["disp_q"] = (x // 32 + 1) * 97 + seq
    f["conf"] = 2
    width = (0, 160, 704, 1280)[kind]
    if width:
        area = f[:, :width]
        area["left"] = rng.integers(0, 256, area.shape, dtype=np.uint8)
        area["conf"] = rng.integers(0, 256, area.shape, dtype=np.uint8)
        area["disp_q"] = rng.integers(0, 6144, area.shape, dtype=np.uint16)
    f["disp_q"][::23, ::7] = 65535
    f["disp_q"][0, :4] = (0, 1, 6143, 65535)
    f["conf"][0, :4] = (0, 2, 146, 255)
    f.flags.writeable = False
    return f


def prepare(seq, codec, pack, files, eyes):
    f = image(seq)
    for name in ("raw_left", "raw_right"):
        identity = sha(f[name].tobytes())
        need(identity not in eyes, "replayed_eye")
        eyes.add(identity)
    origin, crc = sha(f), crc32(f)
    raw = f.tobytes()
    del f
    live, (bad, excluded) = codec.audit(raw, origin, crc)
    del raw
    stored = pack.compress(live)
    params = zstd.get_frame_parameters(stored)
    need(0 < len(stored) <= MAX_BLOCK and params.content_size == BLOCK and params.has_checksum,
         "unexpected_packed_frame")
    for stream, data in zip(files, (stored, live), strict=True):
        need(stream.write(data) == len(data), "short_write")
    return Row(seq, KINDS[(seq-1) % len(KINDS)], origin, crc, sha(live), crc32(live),
               bad, excluded, len(stored), sha(stored))


@contextmanager
def pair(codec, count=COUNT):
    check()
    need(type(count) is int and 1 <= count <= COUNT, "excessive_rows")
    need(shutil.disk_usage(HERE).free >= MAX_BYTES + 128*MIB, "insufficient_disk")
    with (TemporaryFile("w+b", buffering=0, dir=HERE) as packed,
          TemporaryFile("w+b", buffering=0, dir=HERE) as plain):
        files = packed, plain
        compressor = zstd.ZstdCompressor(level=1, write_checksum=True, threads=0)
        rows, eyes = [], set()
        for i in range(count):
            rows.append(prepare(i + 1, codec, compressor, files, eyes))
            check()
        del compressor
        need(len({r.live_crc for r in rows}) == len({r.native_crc for r in rows}) == count,
             "duplicate_exposure")
        need(packed.tell() == sum(r.packed_size for r in rows)
             and plain.tell() == count * BLOCK and packed.tell() + plain.tell() <= MAX_BYTES,
             "spool_size")
        for stream in files:
            stream.flush()
        yield tuple(rows), files


class Lane:
    """One sequential pass. An invalid read poisons this pass, including at EOF."""

    def __init__(self, codec, rows, stream, packed):
        need(type(packed) is bool and 1 <= len(rows) <= COUNT, "invalid_pass")
        self.codec, self.rows, self.stream = codec, rows, stream
        self.z = zstd.ZstdDecompressor(max_window_size=8192) if packed else None
        self.next = 0
        self.failed = False
        stream.seek(0)

    def take(self, row):
        need(not self.failed, "closed_pass")
        self.failed = True
        need(self.next < len(self.rows) and row is self.rows[self.next] and row.seq == self.next + 1,
             "unexpected_exposure")
        size = row.packed_size if self.z else BLOCK
        need(0 < size <= MAX_BLOCK, "invalid_length")
        cycle0 = cycles()
        begin = clock()
        data = self.stream.read(size)
        need(type(data) is bytes and len(data) == size, "short_spool")
        read = clock()
        if self.z:
            need(sha(data) == row.packed_sha, "changed_packed_spool")
            stored = clock()
            payload = self.z.decompress(data, max_output_size=BLOCK, allow_extra_data=False)
            del data
            inflated = clock()
        else:
            # For raw storage the original LIVE SHA below is also the spool SHA.
            payload = data
            stored = inflated = read
        need(type(payload) is bytes and len(payload) == BLOCK and crc32(payload) == row.live_crc,
             "changed_live_crc")
        crc = clock()
        need(sha(payload) == row.live_sha, "changed_live_sha")
        live = clock()
        planes = self.codec.decode(payload, row.invalid, row.excluded)
        end = clock()
        used = cycles() - cycle0
        need(used >= 0, "invalid_cycles")
        self.next += 1
        self.failed = False
        return payload, planes, dict(read=read-begin, packed_sha=stored-read,
                                     inflate=inflated-stored, crc=crc-inflated, live_sha=live-crc,
                                     restore=end-live, wall=end-begin, cycles=used)

    def finish(self):
        need(not self.failed, "closed_pass")
        self.failed = True
        need(self.next == len(self.rows) and self.stream.read(1) == b"", "incomplete_or_trailing")


def one_pass(codec, rows, files, reverse):
    """Compare corresponding immutable outputs after both measurements stop."""
    lanes = (Lane(codec, rows, files[0], True), Lane(codec, rows, files[1], False))
    samples = []
    for row in rows:
        check()
        first = (row.seq - 1 + reverse) % 2
        a = lanes[first].take(row)
        b = lanes[1-first].take(row)
        need(a[0] == b[0], "live_mismatch")
        equal(a[1], b[1])
        packed, plain = (b[2], a[2]) if first else (a[2], b[2])
        samples.append(dict(seq=row.seq, first="plain" if first else "packed",
                            packed=packed, plain=plain))
        del a, b
    for lane in lanes:
        lane.finish()
    check()
    return samples
