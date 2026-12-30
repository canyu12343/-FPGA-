"""LIVE8 and scalar with the SAME compressed bytes, CRC, SHA, output ABI and clock."""
from statistics import median
import json
import sys

from limits import check, need, restrict


def main():
    before = restrict()
    from live_codec import Codec, equal, versions, native, ROOT
    from spool import COUNT, Lane, pair
    from compare import distribution
    from geometry_v11.v20 import live_decode as vec
    from pathlib import Path

    def source():
        return dict(versions()[1],
                    vector_sha=vec.identity()[1],
                    extra={p.relative_to(ROOT).as_posix(): native.digest(p)
                           for p in (vec.SRC, Path(vec.__file__), Path(__file__).resolve())})
    ordinary, fast = Codec(), Codec()
    fast.restore = vec.connect()
    seal = source()
    names = ('scalar', 'live8')
    samples = []
    with pair(ordinary) as (rows, files):
        # Open just one compressed file. Both readers begin at each row's
        # original offset. Seeking is always outside the timed section.
        stream = files[0]
        for rep in range(7):
            readers = [Lane(solver, rows, stream, True) for solver in (ordinary, fast)]
            offset = 0
            for row in rows:
                check()
                first = (rep + row.seq) % 2
                one = dict(seq=row.seq, content=row.kind, first=names[first])
                stream.seek(offset)
                a, p, one[names[first]] = readers[first].take(row)
                stream.seek(offset)
                b, q, one[names[1-first]] = readers[1-first].take(row)
                need(a == b, 'changed_payload')
                equal(p, q)
                offset += row.packed_size
                need(stream.tell() == offset, 'position')
                if rep:
                    samples.append(one)
                del a, b, p, q
            for reader in readers:
                reader.finish()
    need(source() == seal and len(samples) == COUNT*6, 'version_or_count')
    def group(selected):
        for i in {row['seq'] for row in selected}:
            order = [r['first'] for r in selected if r['seq'] == i]
            need(all(order.count(n)==3 for n in names), 'imbalanced_order')
        out = dict(pairs=len(selected))
        for column in ('restore', 'wall', 'cycles'):
            delta = [s['scalar'][column]-s['live8'][column] for s in selected]
            out[column] = {key: distribution([s[key][column] for s in selected]) for key in names}
            out[column].update(median_saved=median(delta), total_saved=sum(delta),
                               wins=sum(v>0 for v in delta))
        return out
    split = {k: group([r for r in samples if r['content']==k])
             for k in sorted(set(r['content'] for r in samples))}
    out = dict(versions=seal, before=before, after=check(), summary=group(samples),
               by_content=split, synthetic=True, full_replay=False, hardware=False,
               warmup=COUNT, unit='ns except counts and thread cycles')
    if '--samples' in sys.argv:
        out['samples'] = samples
    print(json.dumps(out, sort_keys=True, allow_nan=False, separators=(',',':')))


if __name__ == '__main__':
    main()
