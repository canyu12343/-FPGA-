"""Passive D1 status reader. Boot transcripts may straddle an SRAM reload.

Parse each transmitted packet. Report the full window and the segment after
the final C0 waiting state separately. Never operate the serial transmitter.
"""
from pathlib import Path
import hashlib,json,sys,re,time
from collections import Counter
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/"software/host_pc"))
from geometry_v10 import camera_status as cam,region_status as rg
from serial_win32 import Win32Serial
OUT=ROOT/"board_test_kit/results_v10/wired_20261221_1528"

def summarize(rows):
    info=cam.describe(rows)
    data=[r for r in rows if r["kind"]=="regions"]
    info["region_count"]=len(data)
    info["region_gaps"]=cam.gaps(data)
    info["region_errors"]=sum(not r["ok"] for r in data)
    if data:
        info["last_region"]=data[-1]
        info["min_count"]=min(t["components"] for t in data)
        info["max_count"]=max(t["components"] for t in data)
    return info

def probe(p):
    raw=(p/"capture.bin").read_bytes()
    parser=rg.Parser()
    rows=parser.push(raw)
    last=max((i+1 for i,r in enumerate(rows) if r["kind"]=="waiting"),default=0)
    return dict(window=summarize(rows),post_wait=summarize(rows[last:]),
        counters=dict(parser.counters),partial=len(parser.buf),sha=hashlib.sha256(raw).hexdigest(),
        inputs={q.name:hashlib.sha256(q.read_bytes()).hexdigest()
                for q in (Path(rg.__file__),Path(cam.__file__),Path(__file__))})

def folder(name):
    if not re.fullmatch(r"region_[a-z0-9_]{1,36}",name):raise ValueError("folder")
    p=OUT/name
    if p.resolve()!=p:raise ValueError("linked")
    return p

def run(name,seconds):
    if not 1<=seconds<=600:raise ValueError("duration")
    p=folder(name)
    p.mkdir()
    h=Win32Serial("COM9",921600,timeout_ms=60)
    t=time.perf_counter()
    try:
        with (p/"capture.bin").open("xb") as f:
            while time.perf_counter()-t<seconds:
                f.write(h.read(512))
    finally:h.close()
    elapsed=time.perf_counter()-t
    r=probe(p)
    r["elapsed"]=elapsed
    with (p/"summary.json").open("x",encoding="utf8") as f:json.dump(r,f,sort_keys=True,indent=2)
    print(r["counters"],r["post_wait"].get("last_region"))
    if not r["post_wait"]["region_count"] or r["post_wait"]["region_errors"]:raise SystemExit(2)
if __name__=="__main__":run(sys.argv[1],int(sys.argv[2]))
