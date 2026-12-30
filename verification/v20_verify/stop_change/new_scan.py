"""Score nothing. Bind a separate causal trace to every verified LIVE frame."""
from argparse import ArgumentParser
from collections import Counter
from pathlib import Path
import sys
from time import perf_counter
import cv2
import psutil

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'in_motion'))
from ledger import mr, np, versions, unchanged, save, output, basis, signals, ensure
from geometry_v11.v20.stop_change import Timeline


def run(suite, source, name):
    cv2.setNumThreads(1)
    meta = mr.info(suite, source)
    ensure(meta['synthetic'] and not meta['physical'] and not meta['blind'] and
           meta['first_index']==0 and meta['frame_count']==mr.COUNT,
           "only_full_generated_movie")
    log = Timeline(meta["cam"])
    files = versions(Path(__file__).resolve())
    trace, elapsed = [], []
    for i, im, c, h in mr.frames(suite, source):
        ensure(i == len(trace) and c==meta['cam'], "noncausal_order")
        y, q, co = signals(im)
        t = perf_counter()
        state = log.feed(i+1, y, q, co, meta['live_crc'][i])
        elapsed.append((perf_counter()-t)*1e3)
        trace.append(state)
    ensure(len(trace)==meta["frame_count"],"truncated")
    unchanged(files)
    peak=psutil.Process().memory_info().peak_wset/2**20
    ensure(peak<350,"peak_memory")
    ms = np.percentile(elapsed, [50,95,100]).tolist()
    doc = dict(suite=suite, source=source, basis=basis(meta), shard=None, timeline=trace,
               session=log.snapshot(), metric_authorized=False, versions=files,
               selector="stop_change", additional=log.selector.extra, peak_mib=peak,
               ms_median_p95_peak=ms)
    seal=save(output(name, create=True), "scan.json",doc)
    print(doc['session'])
    print("counts",dict(Counter(item[1] for item in trace)), "additional",log.selector.extra,
          "latency",ms,"peak",peak)
    print("SCAN",name,seal)


if __name__=='__main__':
    parser=ArgumentParser()
    for key in ('suite','source','name'):
        parser.add_argument(key)
    run(**vars(parser.parse_args()))
