"""Contrast two physical trials with fixed camera geometry. No known box size."""
from live_binding import RESULTS,require,Path,get,sha,stamp,re,store,decode
from collections import Counter
import argparse


def report(kind,key,leaf):
    require(re.fullmatch(kind+r"_\d{8}_\d{6}_\d{6}",key),"session type")
    path=RESULTS/key/leaf
    require(path.resolve()==path,"redirected path")
    return get(path),sha(path)


def evidence(hw,subject,rim):
    a,f1=report("optics",hw,"summary.json")
    b,f2=report("surface",subject,"report.json")
    c,f3=report("cap",rim,"report.json")
    binding,geom,grid=decode(a["binding"]["wired"])
    require(a["binding"]==b["meta"]["binding"]==get(RESULTS/rim/"start.json")["binding"]==binding and
            a["hardware_matches"] and b["captured"] and b["known_truth"] is False and
            c["physical"] and not c["truth"],"physical data from one session required")
    rows=RESULTS/subject/"scalars.json"
    require(sha(rows)==b["evidence"] and sha(Path(__file__).with_name("surface_optics.py"))==b["meta"]["script"]
        and len(get(rows))==b["checked"],"changed trial")
    data=RESULTS/hw/"numeric.json"
    tim=RESULTS/hw/"timing.json"
    require(sha(tim)==a["timing"] and sha(data)==get(tim)["evidence"],"changed physical receipts")
    source=get(data)
    domain={r["frame_id"] for r in source["rows"]}
    states=[v for v in source["serial"] if v["kind"]=="commit" and v["pair"] in domain]
    require(len(states)==len(domain)==a["matched"],"commits incomplete")
    signals={s:dict(Counter(str(v[s]) for v in states)) for s in
             ("gain_code","exposure_lines","decision","verified","changes")}
    return dict(binding=binding,hashes=[f1,f2,f3],camera=b["cam"],grid=binding["grid"],
          program=b["meta"]["script"],optical=c["inputs"],surface=b["summary"],
          frames=b["frames"],checked=b["checked"],confirmed=b["confirmed"],capture=b["timing"],
          hdr=signals,serial=a["matched"],rates=a["rate"],sccb=a["sensor"],
          single=c["single"],static=c["static"],cap_counts=c["counts"])


def compare(A,B):
    x,y=(evidence(*args) for args in (A,B))
    require(all(x[k]==y[k] for k in ("camera","grid","program","optical")),
            "different measurement pipeline")
    require(x["binding"]["epoch"]!=y["binding"]["epoch"],"versions identical")
    for r in (x,y):
        print("epoch",r["binding"]["epoch"],"checked",r["checked"],"/",r["frames"],
              "localized",r["confirmed"],"hdr",str(r["hdr"])[:180])
    table={}
    for k in ("mu_l","mu_r","invalid","trusted","left_clip","right_clip","seenZ","horizontal","vertical",
              "usable","error50","error90","bad1","sigma"):
        med=[r["surface"].get(k,{}).get("p50") for r in (x,y)]
        table[k]=med
        print(k,*med)
    for r in (x,y):
        print("single",r["single"]["returned"],"static",r["static"]["returned"],r["static"]["rejection"])
    d=RESULTS/("optics_diff_"+stamp()+".json")
    print(d.name,store(d,dict(snapshots=[A,B],medians=table,trials=[x,y],paired_exposures=False,
           physical_truth=False,accuracy_verified=False,code=sha(Path(__file__))),True))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("sessions",nargs=6)
    a=p.parse_args().sessions
    compare(a[:3],a[3:])
