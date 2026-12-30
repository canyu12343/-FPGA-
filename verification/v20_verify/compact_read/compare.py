"""Eight generated LIVE frames, one paired warm-up, six counterbalanced passes."""
from argparse import ArgumentParser
import json
from math import ceil
from statistics import median
import sys

from limits import check, need, restrict


def distribution(values):
    ordered = sorted(values)
    return dict(median=median(ordered), p95=ordered[ceil(.95 * len(ordered)) - 1],
                worst=ordered[-1], total=sum(ordered))


def summarize(samples):
    result = dict(pairs=len(samples))
    for route in ("packed", "plain"):
        result[route] = {key: distribution([s[route][key] for s in samples])
                         for key in samples[0][route]}
    gains = [s["packed"]["wall"] - s["plain"]["wall"] for s in samples]
    result["packed_minus_plain_wall_ns"] = dict(minimum=min(gains), median=median(gains),
                                                maximum=max(gains), total=sum(gains),
                                                plain_faster=sum(v > 0 for v in gains))
    result["packed_minus_plain_cycles"] = sum(s["packed"]["cycles"] - s["plain"]["cycles"]
                                               for s in samples)
    return result


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--samples", action="store_true", help="include individual integer timings")
    args = parser.parse_args()
    startup = restrict()
    from live_codec import BLOCK, Codec, np, versions
    from spool import COUNT, KINDS, one_pass, pair, zstd
    check()
    codec = Codec()
    samples = []
    with pair(codec) as (rows, files):
        sizes = [r.packed_size for r in rows]
        need(max(sizes) - min(sizes) > BLOCK // 2, "insufficient_entropy_range")
        one_pass(codec, rows, files, 0)
        for trial in range(6):
            for s in one_pass(codec, rows, files, trial % 2):
                samples.append(dict(trial=trial + 1, **s))
    need(len(samples) == 6 * COUNT and versions()[1] == codec.binding, "changed_experiment")
    groups = {}
    for kind in KINDS:
        selected = [s for s in samples if rows[s["seq"] - 1].kind == kind]
        need(len(selected) == 12 and sum(s["first"] == "plain" for s in selected) == 6,
             "unbalanced_order")
        groups[kind] = summarize(selected)
    result = dict(synthetic=True, hardware=False, full_replay=False, warmup_pairs=COUNT,
                  units="ns except thread cycles and counts", original_block_bytes=BLOCK,
                  temporary_bytes=sum(sizes) + COUNT * BLOCK, python=sys.version.split()[0],
                  numpy=np.__version__, zstandard=zstd.__version__, versions=codec.binding,
                  start=startup, summary=summarize(samples), by_content=groups,
                  frames=[dict(seq=r.seq, content=r.kind, packed_bytes=r.packed_size,
                               native_sha=r.native_sha.hex(), native_crc=r.native_crc,
                               live_crc=r.live_crc, live_sha=r.live_sha.hex(),
                               packed_sha=r.packed_sha.hex(), invalid=r.invalid,
                               excluded=r.excluded) for r in rows])
    if args.samples:
        result["samples"] = samples
    result["end"] = check()
    print(json.dumps(result, allow_nan=False, sort_keys=True, separators=(",", ":")))


if __name__ == "__main__":
    main()
