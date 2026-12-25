"""Verify paired E99/TX timing trials from local, immutable build products.

Offline. No download instruction, network binding, physical shell or defaults.
"""
import argparse
from pathlib import Path
import re
from dev_pixels import RESULTS,sha,get,store,stamp,require
import io_budget as pads
import lane_timing as rtl
import lane_report
import cloud_postroute as base


def compare(name):
    require(re.fullmatch(r"header_comparison_\d{8}_\d{6}_\d{6}\.json",name),"report")
    log=RESULTS/name
    require(log.resolve()==log,"path")
    row=get(log)
    require(row["parser"]==sha(Path(lane_report.__file__)) and row["wo_load"] is True,
            "parser or configuration")
    a=row["timing"]
    run=rtl.trial(row["experiment"])
    original=rtl.project(row["base"])
    parent=base.inspect(original.name)
    seed=a["seed"]
    p=get(run/"assembly.json")
    require(p["seed"]==seed and 1<=seed<=3 and run.name.endswith("_s"+str(seed)) and
            original.name.endswith("_s"+str(seed)) and p["base"]==row["base"] and
            p["mode"]=="lane_timing_only" and not p["for_board"] and p["epoch"]==99,
            "seed or epoch")
    require(sha(run/"assembly.json")==row["source"] and sha(original/"assembly.json")==p["project"]
            and sha(run/"proof.json")==row["sim"] and
            sha(run/"prj_tasks/pnr_1/generate_bitstream/contest_board_v9.sbit")==row["bit"],
            "build receipt")
    for key,path in (("script",Path(rtl.__file__)),("test",rtl.TB),("module",rtl.RTL)):
        require(p[key]==rtl.sha(rtl.lf(rtl.read(path))),"changed source "+key)
    trial_src=run/"src"
    prev_src=original/"src"
    staged={f.name:sha(f) for f in trial_src.iterdir()}
    require(staged==p["expected"] and set(staged)=={f.name for f in prev_src.iterdir()},"inventory")
    for f in staged:
        val=rtl.read(prev_src/f)
        if f==rtl.HEADER:val=val.replace(prev_src.as_posix().encode(),trial_src.as_posix().encode())
        if f==rtl.MAC:val=rtl.alter(val)
        require(rtl.read(trial_src/f)==val,"non-MAC source change "+f)
    proof=get(run/"proof.json")
    for tag,file in [("elab","elab.log"),("sim","sim.log"),("vvp","eq.vvp")]:
        require(sha(run/file)==proof[tag],"simulation files")
    require(proof["bytes_sha"]==rtl.check_packets(rtl.read(run/"emitted.bin"))
            and b"PASS 64 packets 8 aborts" in rtl.read(run/"sim.log"),"packet proof")
    require(all(a["gates"].values()) and a["gray_dff_count"]==24 and
            a["internal_pass"] and a["external_pass"] is None and not a["field_verified"]
            and row["header_in_netlist"] and row["prepare"]>0,"gates")
    win=pads.windows(run,a)
    prev=get(RESULTS/"timing"/(original.name+".json"))["sta"]
    require(set(prev["clocks"])==set(a["clocks"]) and len(prev["clocks"])==5 and
            set(prev["unconstrained"])==set(a["unconstrained"]) and len(a["unconstrained"])==28
            and row["base_mac"]==prev["worst"]["mac125"],"comparability")
    worst={}
    delta={}
    for k,s in a["clocks"].items():
        old=prev["clocks"][k]
        require(old["period"]==s["period"] and set(old["checks"])==set(s["checks"]) and
                len(s["checks"])==6,"clock or corner change")
        for t,y in s["checks"].items():
            require(y["endpoints"]>0 and y["slack"]>=0. and y["violations"]==0 and
                    y["total_slack"]==0.,"nonzero violations")
            worst[t]=min(worst.get(t,float("inf")),y["slack"])
        delta[k]=round(s["checks"]["Slow Setup"]["slack"]-old["checks"]["Slow Setup"]["slack"],5)
    require(delta["mac125"]==row["delta_ns"],"cross-clock comparison")
    cells={k:v-parent["chip"][k] for k,v in a["resources"].items()}
    card=dict(seed=seed,reference=parent["run"],experiment=run.name,source_sha=row["source"],
         packets=proof["bytes_sha"],camera=parent["design"],receipt=sha(log),delta_ns=delta,
         change=cells,worst=worst,clocks=a["clocks"],window=win,resources=a["resources"],
         same_checks=30,not_for_board=True)
    print("seed",seed,"slack changes",delta,"resources",cells,"DVP",
          [x["required_ns"] for x in win["worst"].values()],"TX",
          [[s["earliest_data_minus_latest_clock_ns"],s["latest_data_minus_earliest_clock_ns"]]
           for s in win["tx"].values()])
    return card


def review(names):
    rows=[compare(n) for n in names]
    require(len(rows)==3 and sorted(r["seed"] for r in rows)==[1,2,3] and
            len({r["packets"] for r in rows})==len({r["camera"] for r in rows})==1,
            "cross-seed identity")
    output=RESULTS/("lane_matrix_"+stamp()+".json")
    print(output.name,store(output,dict(source=sha(Path(__file__)),io=sha(Path(pads.__file__)),
        baseline=sha(Path(base.__file__)),rows=rows,checks=sum(s["same_checks"] for s in rows),
        programmed=False,external_verified=False)))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("reports",nargs=3)
    review(p.parse_args().reports)
