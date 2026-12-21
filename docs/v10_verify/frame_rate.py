"""Summarize per-second preview counters. Deliberate SRAM changes are separate runs.

Every rate uses differences of monotonic counters. Short drops within a run
are retained. Report both whole-window and steady-state numbers.
"""
import json,sys,statistics,hashlib,bisect
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2]
def rates(a,b):
    dt=b['elapsed']-a['elapsed']
    return dict(seconds=dt,received=b['whole']-a['whole'],shown=b['drawn']-a['drawn'],
        received_fps=(b['whole']-a['whole'])/dt,shown_fps=(b['drawn']-a['drawn'])/dt,
        udp_pps=(b['packets']-a['packets'])/dt)
def report(log,stop=None):
    raw=log.read_bytes()
    data=[json.loads(l) for l in raw.splitlines(keepends=True) if l.endswith(b'\n')]
    if stop is not None:data=[x for x in data if x["elapsed"]<=stop]
    if not data or any(x['err'] for x in data):raise ValueError('preview error or empty log')
    if not all(a['elapsed']<b['elapsed'] and a['drawn']<=b['drawn'] and a['whole']<=b['whole']
               and a['packets']<=b['packets'] for a,b in zip(data,data[1:])):raise ValueError('non-monotonic')
    spans=[]
    prev=0.
    for i,x in enumerate(data):
        if not x["live"]:continue
        if not spans or x["elapsed"]-prev>4.:spans.append([])
        spans[-1].append(i)
        prev=x["elapsed"]
    result=[]
    for idx in spans:
        a,b=idx[0],idx[-1]
        if b<=a:continue
        times=[x["elapsed"] for x in data[a:b+1]]
        windows=[]
        for i in range(len(times)):
            j=bisect.bisect_left(times,times[i]+30)
            if j>=len(times):break
            windows.append(rates(data[a+i],data[a+j]))
        s=rates(data[a],data[b])
        s.update(start=times[0],end=times[-1],blank_samples=(b-a+1)-len(idx),rate30=None,
                 bad_at_end=data[b]["stats"].get("bad",0),missing_rows_at_end=data[b]["stats"].get("lost_rows",0))
        if windows:
            fields=["received_fps","shown_fps","udp_pps"]
            s["rate30"]={k:[f([r[k] for r in windows]) for f in (min,statistics.median,max)] for k in fields}
        result.append(s)
    return dict(count=len(data),clock="perf_counter",active_spans=result,all_including_switches=rates(data[0],data[-1]),
                sha=hashlib.sha256(raw).hexdigest(),segmentation="first/last live counter, split at intervals over 4 s")
if __name__=="__main__":
    for p in sys.argv[1:]:
        r=report(Path(p))
        print(p,r['count'])
        for z in r['active_spans']:
            print(*(round(z[k],3) for k in ("start","end","seconds","received","shown","received_fps","shown_fps")),
                z['rate30'] and [round(x,3) for x in z['rate30']['received_fps']])
