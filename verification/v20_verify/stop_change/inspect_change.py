"""Why did a LIVE-only decision abstain? No labels, no image outputs."""
from argparse import ArgumentParser
from itertools import groupby
from pathlib import Path
import sys
import cv2
import psutil

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'in_motion'))
from ledger import mr, ensure, np, signals, output, path, pulses
from geometry_v11.v20 import auto_pose as base
from geometry_v11.v20.auto_pose.timeline import Timeline


def inspect(label, receipt):
    cv2.setNumThreads(1)
    trace, meta = pulses(path(output(label), "scan.json"), receipt)
    log = Timeline(meta['cam'])
    rows = []
    for i, frame, cam, _ in mr.frames(trace['suite'], trace['source']):
        ensure(i == len(rows) and cam == meta['cam'], 'gap')
        y, q, co = signals(frame)
        locked = log.selector.locked
        decision = log.feed(i+1, y, q, co, meta['live_crc'][i])
        ensure(list(decision) == trace['timeline'][i], "decision_change")
        obj = log.selector.plane.locate(q, co, y)
        note = []
        if locked and obj:
            d = base.difference(locked, obj)
            r, c = np.nonzero(locked.occupancy & obj.occupancy)
            delta = (locked.q[r,c].astype(np.int32) - obj.q[r,c])/64.
            widths = (int(r.size), *obj.box)
            note = [d.iou, d.disparity_px, d.flow_px, d.features, *widths]
            if len(c):
                b = ((c-c.min())*4)//(c.max()-c.min()+1)
                sections = [delta[b==k] for k in range(4)]
                note += [np.median(x) if len(x) else 0. for x in sections]
                note += [len(x) for x in sections]
                note += [np.percentile(abs(delta),85),
                         float(base.opposed_depth(locked,obj))]
            else:
                note += [0]*10
        rows.append((i+1, decision[1], note))
    ensure(log.snapshot()==trace['session'], "requests_change")
    print('start/end status | iou disparity flow features | common rect[x,y,w,h] | four signed disparity shifts, counts, abs85 opposed')
    for status, group in groupby(rows,key=lambda item:item[1]):
        block=list(group)
        if len(block)<6:continue
        vals=[v[2] for v in block if v[2]]
        med=np.median(vals,axis=0).round(3).tolist() if vals else []
        print(block[0][0],block[-1][0],status,med)
    print('peak MiB',round(psutil.Process().memory_info().peak_wset/2**20,2))


if __name__=='__main__':
    cli=ArgumentParser(description=__doc__)
    cli.add_argument('label')
    cli.add_argument('receipt')
    inspect(**vars(cli.parse_args()))
