"""Cross-check an A3 replay against an independent reference and PDS sources."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import re

ROOT=Path(__file__).resolve().parents[2]
BASE=ROOT/"board_test_kit/results_v8/A3_20261219_200801_791"
def require(test,why):
    if not test:raise ValueError(why)
def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()
def sources(csv_path):
    rows={}
    with csv_path.open(encoding="utf-8-sig",newline="") as f:
        for row in csv.DictReader(f):
            p=Path(row["Path"])
            require(ROOT/".sim_out" in p.resolve().parents,"unexpected source location")
            require(digest(p)==row["Hash"].lower(),"changed source "+str(p))
            rows.setdefault(p.name,set()).add(row["Hash"])
    return rows
def frames(directory):
    path=directory/"swap1_II1_run.log"
    require((directory/"status.txt").read_text(encoding="utf-8-sig").strip()=="failed=0","nonzero job status")
    data=[dict(re.findall(r"([a-z0-9_]+)=([^\s]+)",line)) for line in path.read_text(encoding="utf-8-sig").splitlines()
          if line.startswith("frame=")]
    require(len(data)==30,"expected 30 frames")
    for i,r in enumerate(data,1):
        req=dict(frame=i,ok=1,cycles=942167,cam=921600,st=921600,fwd=921600,rev=921600,
                 blocked_rev=0,win_stall=0,other_stall=0,ii_gap=0,rj_err=0,bad=0,drop=0,
                 lrc=921600,ref=921600,fill=921600,reason=0)
        require(all(int(r[key])==v for key,v in req.items()),f"frame {i} counter mismatch")
        require(re.fullmatch("[a-f0-9]{8}",r["crc32"]),f"frame {i} CRC")
    return data,digest(path)
def compare(candidate,pnr):
    sim=sources(candidate/"hashes.csv")
    syn=sources(pnr/"sources.csv")
    require("sgm_feedback_v6.v" in sim,"feedback RTL not in simulation")
    for k,v in sim.items():
        if k=="sim_720p_verilator_v7.cpp":continue
        require(k in syn and v==syn[k] and len(v)==1, "simulation/synthesis mismatch "+k)
    a,ahash=frames(BASE)
    b,bhash=frames(candidate)
    require(a==b,"raw counters or CRC disagree")
    return dict(reference=str(BASE),candidate=str(candidate),pnr_source_dir=str(pnr),
                frames=len(b),cycles=int(b[0]["cycles"]),crc_equal=True,counters_equal=True,
                ref_sha256=ahash,candidate_sha256=bhash,matching_sources=len(sim.keys()&syn.keys()),
                frame_rate_per_100MHz=100e6/int(b[0]["cycles"]),min_MHz_60Hz=int(b[0]["cycles"])*60e-6)
if __name__=="__main__":
    ap=argparse.ArgumentParser()
    ap.add_argument("sim")
    ap.add_argument("pds")
    ap.add_argument("--save",action="store_true")
    a=ap.parse_args()
    sim=ROOT/"verification/board_test_kit/results_v9"/a.sim
    pnr=ROOT/".sim_out/pds_v9"/a.pds
    if sim.parent!=ROOT/"verification/board_test_kit/results_v9" or pnr.parent!=ROOT/".sim_out/pds_v9":ap.error("use run names")
    result=compare(sim,pnr)
    print(json.dumps(result,indent=2))
    if a.save:
        with (sim/f"vs_v8_{pnr.name}.json").open("x",encoding="utf8") as f:
            json.dump(result,f,indent=2)

