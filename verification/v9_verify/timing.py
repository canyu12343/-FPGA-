"""Extract only routed core metrics. A constraint violation fails a core run.
No board claims. Separate logic LUTs, physical LUT slots, LUTM and DRM grids.
"""
import argparse
from pathlib import Path
import json, re, hashlib

ROOT=Path(__file__).resolve().parents[2]
def read(p):return p.read_text(encoding="utf8",errors="replace")
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def require(x,label):
    if not x:raise ValueError(label)
    return x
def scan(directory,seed):
    jobs=list(directory.glob(f"720p96_ii1_v7_s{seed}_*ns/prj_tasks"))
    require(len(jobs)==1,"ambiguous or missing project")
    tasks=jobs[0]
    requested=float(tasks.parent.name.split("_")[-1][:-2].replace("p","."))
    paths=[tasks/"pnr_1/report_timing/v6_top_inst.rtr",tasks/"pnr_1/place_route/v6_top_inst.ror",
           tasks/"syn_1/synthesize/v6_top_inst.snr",directory/f"ii1-{seed}.log"]
    rtr,ror,snr,log=map(read,paths)
    target,hz,applied,period,slack=require(re.search(r"clk_core\s+([.\d]+) MHz\s+([.\d]+) MHz\s+([.\d]+)\s+([.\d]+)\s+([+\-.\d]+)",rtr),"performance").groups()
    require(abs(requested-float(applied))<.0001 and abs(float(target)-1000./requested)<.002,"wrong clock period")
    timing={}
    for corner in ("Slow","Fast"):
        for kind in ("Setup","Hold","Minimum Pulse Width"):
            block=rtr.split(f"{kind} Summary({corner} Corner):",1)[1].split("Summary(",1)[0]
            text=require(re.search(r"^ *clk_core\s+(?:clk_core\s+)?([+.\d-]+)\s+([+.\d-]+)\s+(\d+)\s+(\d+)\s*$",block,re.M),"missing check")
            w,t,v,total=text.groups()
            timing[corner+" "+kind]=dict(slack=float(w),total_slack=float(t),violations=int(v),endpoints=int(total))
    require(abs(float(slack)-timing["Slow Setup"]["slack"])<=.001,"performance vs setup")
    def amount(tag,n):
        vals=re.findall(r"^\|\s*\+?\s*"+re.escape(tag)+r"\s*\|\s*(\d+)\s*\|",ror,re.M)
        require(len(vals)==n,tag+" ambiguous "+str(vals[:10]))
        return sum(map(int,vals))
    util=dict(physical_lut=amount("LUT",2),logic_lut=amount("LUT as Logic",2),
              lutm=amount("LUT as Memory",1),ff=amount("FF",2),drm_grid=amount("DRM(grid)",1),apm=amount("APM",1))
    start=require(re.search(r"^Startpoint\s*:\s*(\S+)",rtr,re.M),"from")[1]
    end=require(re.search(r"^Endpoint\s*:\s*(\S+)",rtr,re.M),"to")[1]
    levels=int(require(re.search(r"Logic Levels:\s*(\d+)",rtr),"levels")[1])
    no_adm=all("Adm-4096" not in text for text in [snr,ror,rtr,log])
    passed=("All Constraints Met" in rtr and "PDS v7 BUILD DONE" in log and no_adm and util["lutm"]==0
            and all(t["endpoints"]>0 and t["violations"]==0 and t["slack"]>=0 for t in timing.values())
            and util["physical_lut"]<=159800*.75 and util["drm_grid"]<=415*.80 and util["apm"]<=740*.70)
    return dict(project=str(directory),seed=seed,period_ns=requested,fmax_mhz=float(hz),critical_ns=float(period),
                checks=timing,util=util,slow_path=dict(start=start,end=end,levels=levels),no_adm4096=no_adm,
                passed=passed,evidence={p.name:sha(p) for p in paths})
if __name__=="__main__":
    ap=argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("seed",type=int)
    ap.add_argument("--save",action="store_true")
    ap.add_argument("--v8",action="store_true")
    opt=ap.parse_args()
    p=ROOT/(".sim_out/pds_v8" if opt.v8 else ".sim_out/pds_v9")/opt.run
    if not re.fullmatch(r"\d{8}_\d{6}_\d{3}",opt.run):ap.error("run id")
    rec=scan(p,opt.seed)
    print(rec["passed"],rec["fmax_mhz"],rec["checks"]["Slow Setup"],rec["util"],rec["slow_path"])
    if opt.save:
        out=ROOT/"verification/board_test_kit/results_v9/timing"
        out.mkdir(exist_ok=True)
        with (out/f"{opt.run}_s{opt.seed}.json").open("x",encoding="utf8") as f:
            json.dump(rec,f,indent=2)

