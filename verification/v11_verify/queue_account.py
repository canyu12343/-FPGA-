"""Join attestations and per-interval deltas. Offline only, never sets NIC properties."""
from collections import defaultdict
from pathlib import Path
import argparse
import re
from dev_pixels import RESULTS,require,get,store,sha,stamp

MODES=("direct","wide","iocp")


def read(group):
    require(re.fullmatch(r"queue_\d{8}_\d{6}_\d{6}",group),"trial")
    folder=RESULTS/group
    require(folder.resolve()==folder,"path")
    job=get(folder/"plan.json")
    order=job["order"]
    require(order[:3]==order[3:][::-1] and sorted(order[:3])==sorted(MODES) and
            job["script"].lower()==sha(Path(__file__).with_name("compare_queues.ps1")),"schedule")
    profile=None
    rows=[]
    seen=set()
    for i,mode in enumerate(order,1):
        receipt=folder/f"row{i}.json"
        note=get(receipt)
        k=note["session"]
        require(re.fullmatch(r"contest_\d{8}_\d{6}_\d{6}",k) and note["reader"]==mode and
                note["order"]==i and k not in seen,"session")
        seen.add(k)
        run=RESULTS/k
        require(run.resolve()==run and note["start"].lower()==sha(run/"start.json") and
                note["sha"].lower()==sha(run/"summary.json"),"attestation")
        a,b=get(run/"start.json"),get(run/"summary.json")
        identity=(a["files"],a["binding"],a["seconds"],a["history"])
        if profile is None:profile=identity
        require(a["binding"]["epoch"]==99 and a["binding"]["done"] and not a["history"]
                and a["seconds"]==job["seconds"] and a["reader"]==mode and identity==profile,
                "changed code, duration, reader or profile")
        r=b["receiver"]
        stats=b["totals"]
        seq=1+((b["last"]-b["first"])&0xffffffff)
        require(not b["failure"] and b["valid_interval"] and not b["stored_images"] and
                r["readers"]["native"]["mode"]==mode and b["complete"]==stats["received"] and
                b["expected"]==seq and seq-b["complete"]==stats.get("missing",0),"frame count")
        t=note["nic"]
        require(all(type(v) is int and v>=0 for v in t.values()) and t["unicast"]>0,"counters")
        x=dict(reader=mode,session=k,note=sha(receipt),measurement=note["sha"].lower(),
               sensor=b["hardware_hz"],rx=b["rx_hz"],seconds=b["seconds"],complete=b["complete"],
               expected=seq,gaps=seq-b["complete"],analysed=stats.get("analysed",0),
               loc_faults=stats.get("loc_errors",0),alerts=stats.get("late_alerts",0),
               receiver_ms=r["lag_ms"],spool_ms=r["max_lag_ms"],reopens=r["rebinds"],
               omissions=r["relay"]["omitted"],overrun=b["wire"].get("spool_overrun",0),
               rejected=dict(b["wire"]),kernel_discard=r["discarded_kernel"],
               discard=t["discard"],errors=t["errors"],unicast=t["unicast"],wall=note["wall"],
               min_ram=note["min_ram"],min_commit=note["min_commit"])
        rows.append(x)
        print(i,mode,k,seq,x["gaps"],round(x["rx"],3),x["discard"],x["overrun"],
              x["omissions"],round(x["spool_ms"],2),x["min_ram"],x["min_commit"])
    return dict(groups=group,attestation=sha(folder/"plan.json"),trials=rows)


def total(rows):
    a={k:sum(r[k] for r in rows) for k in
       ("seconds","complete","expected","analysed","gaps","discard","errors","unicast","overrun",
        "reopens","omissions","alerts","loc_faults")}
    return dict(a,trials=len(rows),effective=a["complete"]/a["seconds"],
                yield_pct=100.*a["complete"]/a["expected"],worst_spool_ms=max(v["spool_ms"] for v in rows))


def report(groups):
    experiments=[read(group) for group in groups]
    modes=defaultdict(list)
    ids=set()
    for x in experiments:
        for r in x["trials"]:
            modes[r["reader"]].append(r)
            require(r["session"] not in ids,"duplicate")
            ids.add(r["session"])
    summary={k:total(modes[k]) for k in MODES}
    for mode,y in summary.items():
        print(mode,y["complete"],y["expected"],y["gaps"],round(y["effective"],4),
              round(y["yield_pct"],4),y["discard"],y["overrun"],y["omissions"])
    f=RESULTS/("queue_report_"+stamp()+".json")
    print(f.name,store(f,dict(source=sha(Path(__file__)),experiments=experiments,summary=summary,
        host_only=True,driver_changes=False,images=False)))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("trials",nargs="+")
    report(p.parse_args().trials)
