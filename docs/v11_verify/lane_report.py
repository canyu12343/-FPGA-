"""Read all five clocks and compare like seeds. Never a device-loading proof."""
import argparse
import re
from pathlib import Path
from lane_timing import gate,trial,project
from optical_gate import validate,queue
from dev_pixels import sha,store,stamp,require,RESULTS,get
from cloud_postroute import inspect


def report(run):
    note=gate(run)
    d=trial(run)
    a=validate(d,reference=True)
    require(a["seed"]==note["seed"] and a["external_pass"] is None and
            a["gray_dff_count"]==24 and len(a["clocks"])==5,"clock or topology")
    require(queue(d)["count"]==24,"Gray")
    mac=a["worst"]["mac125"]
    log=(d/"build.log").read_text(encoding="utf8",errors="replace")
    net=d/"prj_tasks"/"syn_1"/"synthesize"/"contest_board_v9_syn.vm"
    nodes=net.read_text(encoding="utf8",errors="replace")
    placed=d/"prj_tasks"/"pnr_1"
    status=(d/"status.log").read_text(encoding="utf8",errors="replace")
    require(re.search("^GBE_V9_COMPLETE\\s*$",log,re.M) and
            "DONE "+run in status and not re.search(r"^E:|Adm-4096",log,re.M),"build log")
    sbit=placed/"generate_bitstream"/"contest_board_v9.sbit"
    require(sbit.exists() and sbit.resolve()==sbit and sbit.stat().st_size>10000,"image")
    names=[k for k in nodes.splitlines() if "prepare" in k and "GTP_DFF" in k]
    block="osc9_header_v12" in nodes
    for name,desc in a["clocks"].items():
        tests=desc["checks"]
        require(len(tests)==6 and all(w["endpoints"]>0 for w in tests.values()),"corner coverage")
        print(name,{k:v["slack"] for k,v in tests.items()})
    # Do not silently compare to another seed if the active station is s1.
    base=note["base"]
    b=inspect(base)
    current=get(RESULTS/"timing"/(base+".json"))
    if a["seed"]==current["sta"]["seed"]:
        same_worst=current["sta"]["worst"]["mac125"]
        require(current["sources"]==sha(project(base)/"assembly.json"),"stale base")
        delta=round(mac["slack"]-same_worst["slack"],4)
    else:
        same_worst=delta=None
    path=RESULTS/("header_comparison_"+stamp()+".json")
    print("seed",a["seed"],a["gates"],a["resources"],"tokens",len(names),block)
    print("MAC",mac,"change",delta)
    print(path.name,store(path,dict(experiment=run,base=b["run"],timing=a,wo_load=True,
        header_in_netlist=block,prepare=len(names),base_mac=same_worst,delta_ns=delta,
        source=sha(d/"assembly.json"),sim=sha(d/"proof.json"),bit=sha(sbit),parser=sha(Path(__file__)))))
    require(a["internal_pass"],"failed internal timing or implementation gate")


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("run")
    report(parser.parse_args().run)
