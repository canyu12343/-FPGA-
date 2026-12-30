"""Replay the audited compact LIVE channel. Open a STILL only after its request.

A temporary sequential spool holds synthetic public LIVE bytes only. The test
exercises the same native unpacker as the OSH4 host at one completion per
exposure. There are no Ethernet datagrams, display, or physical frame times.
"""

import ctypes as ct
from dataclasses import dataclass
from hashlib import sha256
from pathlib import Path
import shutil
from time import perf_counter
from zlib import crc32

import numpy as np
import zstandard as zstd

import bridge
from bridge import mr, ensure, wire
from geometry_v11.v20 import wire_native as native, slot_project

N = wire.COUNT * wire.DTYPE.itemsize
BLOCK = wire.LIVE * wire.PAYLOAD
MiB = 1048576


def decode_counts(raw, bad, excluded, fn):
    ensure(type(raw) is bytes and len(raw) == BLOCK, "wrong_length")
    shape = (wire.HEIGHT, wire.WIDTH)
    q, c, m, p = [np.empty(shape, dtype=k) for k in ("<u2", "u1", bool, "u1")]
    rc = fn(
        ct.c_char_p(raw),
        BLOCK,
        q.ctypes.data,
        c.ctypes.data,
        m.ctypes.data,
        p.ctypes.data,
        wire.COUNT,
        bad,
        excluded,
    )
    ensure(rc == 0, "bad_live_or_count")
    for v in (q, c, m, p):
        v.flags.writeable = False
    return q, c, m, p


@dataclass(frozen=True)
class Receipt:
    item: object
    invalid: int
    excluded: int
    size: int
    sha: bytes
    zipped: bytes


def path_for_spool():
    root = Path(__file__).resolve().parents[3]
    out = root / ".sim_out" / "v20"
    ensure(
        out.is_dir() and out.resolve() == out and out.is_relative_to(root),
        "wrong_spool_root",
    )
    # Worst case 605 uncompressible frames. No second spool or persistent copy.
    ensure(shutil.disk_usage(out).free > 22 * 1024**3, "insufficient_temporary_space")
    return out


def public(item, raw, receipt, fn):
    ensure(
        item is receipt.item
        and crc32(raw) == item.live_crc
        and sha256(raw).digest() == receipt.sha,
        "changed_live_stream",
    )
    return decode_counts(raw, receipt.invalid, receipt.excluded, fn)


class Channel:
    def __init__(self, prefix, stream, *, vector_live=False):
        ensure(
            prefix.suite == "movie_a"
            and len(prefix.exposures) == mr.COUNT
            and prefix.ready,
            "not_sealed_movie",
        )
        self.storage = stream
        self.prefix = prefix
        self.index = 0
        self.rows = []
        self.opened = []
        self.z = zstd.ZstdDecompressor(max_window_size=8192)
        self.fn = native.connect().osh4_restore
        self.live8 = None
        if vector_live:
            from geometry_v11.v20 import live_decode
            self.live8 = live_decode.identity()
            self.fn = live_decode.connect()
            ensure(self.live8 == live_decode.identity(), "replaced_live8")
        self._audit()
        self.storage.seek(0)
        self.folder = mr.root(prefix.suite)

    def _audit(self):
        start = perf_counter()
        pack = zstd.ZstdCompressor(level=1, write_checksum=True)
        for clock, item, data in bridge.stream(self.prefix):
            ensure(
                item is self.prefix.exposures[len(self.rows)]
                and item.seq == len(self.rows) + 1,
                "changed_order",
            )
            ensure(len(data) == N and crc32(data) == item.native_crc, "wrong_native")
            src = np.frombuffer(data, wire.DTYPE).reshape(wire.HEIGHT, wire.WIDTH)
            payload = bytes(mr.codec.live(src))
            ensure(
                len(payload) == BLOCK and crc32(payload) == item.live_crc,
                "changed_projection",
            )
            raw = pack.compress(payload)
            ensure(0 < len(raw) <= BLOCK + 65536, "excessive_spool")
            q, c, m, p, bad, excluded = slot_project.convert(data)
            row = Receipt(
                item,
                bad,
                excluded,
                len(raw),
                sha256(payload).digest(),
                sha256(raw).digest(),
            )
            decoded = public(item, payload, row, self.fn)
            reference = wire.unpack(payload, False)
            for x, y, z in zip(decoded, (q, c, m, p), reference[:4], strict=True):
                ensure(
                    not x.flags.writeable
                    and x.dtype == y.dtype == z.dtype
                    and np.array_equal(x, y)
                    and np.array_equal(y, z),
                    "not_equivalent",
                )
            ensure(self.storage.write(raw) == len(raw), "spool_write")
            self.rows.append(row)
            del x, y, z, src, raw, data, payload, q, c, m, p, reference, decoded
        self.storage.flush()
        self.size = self.storage.tell()
        self.seconds = perf_counter() - start
        ensure(
            len(self.rows) == mr.COUNT and self.size == sum(r.size for r in self.rows),
            "short_provider",
        )

    def stream(self, prefix):
        ensure(prefix is self.prefix and self.index == 0, "reused_live")
        for row in self.rows:
            start = perf_counter()
            compressed = self.storage.read(row.size)
            ensure(
                len(compressed) == row.size
                and sha256(compressed).digest() == row.zipped,
                "changed_spool",
            )
            raw = self.z.decompress(
                compressed, max_output_size=BLOCK, allow_extra_data=False
            )
            del compressed
            yield start, row.item, raw
            del raw
        ensure(self.storage.read(1) == b"", "trailing_spool")

    def __call__(self, item, data, history, start):
        ensure(
            not history and self.index < len(self.rows) and item.seq == self.index + 1,
            "unexpected_request",
        )
        rec = self.rows[self.index]
        fields = public(item, data, rec, self.fn)
        self.index += 1
        return (
            bridge.wire.Frame(
                bridge.walk.PROFILE,
                item.seq,
                round(item.seq * bridge.contract.PERIOD),
                0,
                865,
                865,
                item.live_crc,
                rec.invalid,
                rec.excluded,
                647333,
                start,
                perf_counter(),
                0,
                *fields,
                None
            ),
            None,
        )

    def still(self, live, item, raw):
        # Called on History's existing FIFO. Validate a *previously issued*
        # command before opening any original. No next generation can be
        # authorised until all eight captures from this one have joined.
        start = perf_counter()
        position = self.history.offset(live.seq)
        ensure(
            0 <= position < 8
            and item.seq == live.seq
            and item is self.rows[item.seq - 1].item
            and live.crc == item.live_crc == crc32(raw)
            and position == len(self.opened) % 8,
            "unrequested_or_reordered_still",
        )
        slot, index = divmod(item.seq - 1, mr.N)
        path = mr.path(mr.location(self.folder, slot), "stream.bin")
        with path.open("rb", buffering=0) as src:
            src.seek(index * N)
            data = src.read(N)
        ensure(
            len(data) == N
            and sha256(data).digest() == item.sha
            and crc32(data) == item.native_crc,
            "different_source",
        )
        f = bridge.still(live, item, data)
        self.opened.append([item.seq, position, start, perf_counter()])
        return f

    def attach(self, flow):
        self.history = flow.history
        flow.pipeline.driver = Driver(self)
        return flow

    def summary(self):
        ensure(self.index == len(self.rows) == mr.COUNT, "incomplete_live")
        expected = [
            seq + bridge.LAG + i for _, seq in self.history.commands for i in range(8)
        ]
        ensure(expected == [o[0] for o in self.opened], "orphaned_still")
        receiver = native.digest(native.names()[0])
        if self.live8 is not None:
            from geometry_v11.v20 import live_decode
            ensure(live_decode.identity() == self.live8
                   and self.fn is live_decode.connect(), "changed_live8")
            receiver = self.live8[1]
        return dict(
            reference_roundtrips=self.index,
            reference_roundtrip_s=self.seconds,
            compact=dict(
                layout="OSH4_LIVE",
                payload=BLOCK,
                exposures=self.index,
                total_bytes=BLOCK * self.index,
                spool_bytes=self.size,
                still=self.opened,
                still_bytes=N * len(self.opened),
                compression=zstd.__version__,
                receiver=receiver,
            ),
        )


class Driver:
    """Pass through the original one-slot pipeline and its clock unchanged."""

    def __init__(self, channel):
        self.stream = channel.stream
        self.still = channel.still

    def __getattr__(self, name):
        return getattr(bridge, name)
