"""Current-frame localisation on TRAIN-only camera projections, plus matched flat-print controls."""
from pathlib import Path
import json,argparse
from datetime import datetime
from compare_runtime_fit import ROOT,OUT,sha,manifests,inputs,cv2,np
from test_contest_locator import score,GROUPS,TRAIN
from contest_thin_surface_v9 import locate,depth_locator

HERE=Path(__file__).resolve()
FAR=ROOT/".sim_out/v9/far_vga_train_20261220_172319_888415"
SIGNED="ab20e2d88453f9418412e0d901222aade16779dea006962abfc21ba3013c1c50"
MODES={"depth":depth_locator,"checked":locate}


def sources():
    paths=[HERE,*(HERE.parent/n for n in ("compare_runtime_fit.py","test_contest_locator.py","train_vga_far.py"))]
    paths+=[ROOT/"software/host_pc"/(s+".py") for s in ("contest_thin_surface_v9","contest_locator_v9","udp_contest_v9",
                                              "contest_geometry_v9","plane_alignment_v9","workstation_depth_v9")]
    return {p.relative_to(ROOT).as_posix():sha(p) for p in paths}


def far_data():
    filename=FAR/"manifest.json"
    if sha(filename)!=SIGNED:raise ValueError("unverified training control bank")
    bank=json.loads(filename.read_bytes())
    keys={p.parent.name for p in TRAIN.glob("*/annotations.json")}
    rows=bank["rows"]
    if (not bank["only_train"] or len(rows)!=80 or len(keys)!=10 or
        {r["info"]["scene"] for r in rows}!=keys):raise ValueError("unexpected controls")
    for i,it in enumerate(rows):
        info=it["info"]
        if (it["file"]!=f"view_{i:03d}.npz" or info["raised"]!=(i%2==0) or
            (info["truth"][2]>0)!=info["raised"] or info["z"] not in (2000,3000)):
            raise ValueError("mispaired control")
        if i%2:
            prev=rows[i-1]
            if (it["cam"]!=prev["cam"] or info["truth"][:2]!=prev["info"]["truth"][:2] or
                any(info[k]!=prev["info"][k] for k in ("yaw","z","pitch","scene"))):raise ValueError("pair")
    return rows


def far_inputs(i,item):
    path=FAR/f"view_{i:03d}.npz"
    if sha(path)!=item["sha256"]:raise ValueError("changed control")
    with np.load(path,allow_pickle=False) as a:
        return tuple(a[k] for k in ("left","right","q","conf"))


def observations():
    for group,(digest,rows) in manifests().items():
        for i,it in enumerate(rows):
            yield group,digest,i,it,inputs(group,i,it)
    for i,it in enumerate(far_data()):
        yield "far_vga",SIGNED,i,it,far_inputs(i,it)


def metrics(rows):
    def perc(samples):
        if not samples:return None
        return np.round(np.percentile(samples,[50,95]),4).tolist()
    result={}
    for name in MODES:
        sub=[x[name] for x in rows]
        errors=[x["score"]["surface_3d_error_mm"] for x in sub if "surface_3d_error_mm" in x["score"]]
        result[name]=dict(n=len(sub),found=sum(r["result"]["found"] for r in sub),
              roi50=sum(r["score"].get("pass_roi",False) for r in sub),
              false_positives=sum(r["score"].get("false_positive",False) for r in sub),
              misses=sum(not r["result"]["found"] and "false_positive" not in r["score"] for r in sub),
              error_mm=perc(errors),observed_ms=perc([r["result"]["ms"] for r in sub]),
              corroborated=sum(r["result"].get("evidence")=="two_eyes_q6_ring" for r in sub))
    return result


def evaluate(saved=None):
    source=sources()
    cases=[]
    for group,digest,i,item,data in observations():
        left,right,q,c=data
        for v in data:v.setflags(write=False)
        results={}
        for name in list(MODES)[::1 if i%2==0 else -1]:
            out=MODES[name](q,c,item["cam"],(left,right))
            if not np.isfinite(out["ms"]) or out["ms"]<=0:raise ValueError("timing")
            results[name]=out
        # Only the scorer sees the camera pose, labels, distance and samples' class.
        real=item["info"].get("raised",True)
        row=dict(group=group,index=i,manifest=digest,sha256=item["sha256"],raised=real,z=item["info"]["z"])
        for name,out in results.items():
            s=score(out,item["info"],item["cam"],q.shape) if real else dict(false_positive=bool(out["found"]))
            if saved:
                old=saved["cases"][len(cases)][name]["result"]["ms"]
                if not np.isfinite(old) or old<=0:raise ValueError("recorded time")
                out["ms"]=old
            row[name]=dict(result=out,score=s)
        cases.append(row)
        if len(cases)%40==0:print("completed",len(cases),flush=True)
    if len(cases)!=200 or source!=sources():raise ValueError("source or case change")
    by={}
    for r in cases:
        kind=r["group"]+"_"+str(r["z"])+("_flat" if not r["raised"] else "")
        by.setdefault(kind,[]).append(r)
    by["original_120"]=cases[:120]
    by["far_vga_raised"]=cases[120::2]
    by["far_vga_flat"]=cases[121::2]
    summary={k:metrics(v) for k,v in by.items()}
    for k in ("original_120","far_vga_raised","far_vga_flat"):
        print(k,summary[k])
    return dict(training_only=True,physical_tested=False,dimension_claim=False,source=source,summary=summary,cases=cases)


def main():
    p=argparse.ArgumentParser()
    p.add_argument("--check",type=Path)
    args=p.parse_args()
    cv2.setNumThreads(1)
    saved=None if args.check is None else json.loads(args.check.read_bytes())
    result=evaluate(saved)
    encoded=json.dumps(result,allow_nan=False,indent=2)
    if saved:
        if json.loads(encoded)!=saved:raise ValueError("replayed scores, source or evidence differ")
        print("PASS exact geometry and decisions",sha(args.check))
    else:
        dest=OUT/("surface_train_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f")+".json")
        with dest.open("x",encoding="utf8") as f:f.write(encoded)
        print(dest)


if __name__=="__main__":main()
