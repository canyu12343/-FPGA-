"""Post-route evidence for the additional split feedback timing probe.

The first multi-seed certificate and its parser are immutable. This reader
checks the new hierarchy explicitly, joined to the verified 30-frame replay.
"""
from timing_v10 import (scan,critical,sha,inputs,read,BASE,ROOT,OUT,
                        Path,re,json,require,sys,save)
from core_certificate import implementation,hash_text
from frame_check import verify,compare

def preparation(run,a3):
    require(re.fullmatch(r"\d{8}_\d{6}_\d{3}",run) and
            re.fullmatch(r"A3_\d{8}_\d{6}_\d{3}",a3),"wrong key")
    d=BASE/run
    m=json.loads((d/"strategy.json").read_bytes())
    sim=OUT.parent/a3
    replay=verify(sim)
    used=inputs(d)
    r=compare(sim,d)
    require(r["frames"]==30 and r["cycles"]==942167 and r["crc_equal"] and r["counters_equal"] and
            r["matching_sources"]==24 and replay["all_frames_equal"],"incomplete A3")
    require(m["run"]==run and m["grid"] and m["curve"] and m["design"]=="split" and
            f"-fanout_guide {m['fanout']}" in read(d/"src/build_v7.tcl"),"wrong target")
    feedback=read(d/"src/fpga_core/sgm_feedback_v6.v")
    require("sgm_min_split_v10 aux" in feedback and "parameter MIN_CACHE = 1" in feedback and
            "module sgm_min_split_v10" in feedback and
            ("store_enable" in read(d/"src/fpga_core/remap_bilinear.v"))==m["remap_store"],"wrong variant")
    return d,m,sim,used,replay

def report(run,seed,a3):
    d,m,sim,used,replay=preparation(run,a3)
    rec=scan(d,seed)
    require(seed in m["seeds"] and round(rec["period_ns"]*1000)==m["period_ps"],"strategy")
    canon,sig=implementation(d,seed,m,sim)
    rtr=next(d.glob(f"720p96_ii1_v7_s{seed}_*ns/prj_tasks/pnr_1/report_timing/v6_top_inst.rtr"))
    paths=critical(read(rtr))
    require(abs(paths[0]["slack"]-rec["checks"]["Slow Setup"]["slack"])<=.001,"worst mismatch")
    return dict(rec,strategy=m,inputs=used,slow_paths=paths,core_only=True,board=False,
                replay=replay,replay_dir=a3,recipe=hash_text(json.dumps(canon,sort_keys=True)),implementation=sig,
                tool_sha256=sha(Path(__file__)),dependencies={p.name:sha(p) for p in
                 (ROOT/"verification/v9_verify/timing.py",*[Path(__file__).with_name(n+".py") for n in
                   ("frame_check","timing_v10","core_certificate")])})
if __name__=="__main__":
    run,a3=sys.argv[1:3]
    if len(sys.argv)==3:print(preparation(run,a3)[-1])
    else:
        r=report(run,int(sys.argv[3]),a3)
        print(r["passed"],r["fmax_mhz"],r["checks"]["Slow Setup"],r["checks"]["Fast Hold"],r["util"])
        for t in r["slow_paths"]:print(t["slack"],t["levels"],t["route_pct"],t["start"][-95:],t["end"][-90:])
        if "--save" in sys.argv:print(save(r))
