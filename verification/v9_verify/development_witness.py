"""Cross-check previously rejected fits on the 10 training shapes only.

Never route a result into the station. Labels are used strictly for scoring.
"""
from pathlib import Path
from datetime import datetime
import json,argparse
from compare_runtime_fit import (ROOT,OUT,manifests,inputs,measure_box_v9,score,
                                 measurement_gate,verify,sha,np,cv2)
BASE=OUT/"fit_numeric_20261220_170126_342104.json"
DIGEST="ee78a674288178eaa47845440833b772f69d08cb1554a1d931dec140803199f2"
STAGE=ROOT/".sim_out/v9"/("proposals_"+DIGEST[:12])
STAGE_ID="1dbe1ecbeb6c9de51ed1fe9aa979b0cb62237cc9717f9d2db74f2c7db69895a0"


def development():
    if sha(BASE)!=DIGEST:raise ValueError("original development receipt")
    verify(BASE)
    return json.loads(BASE.read_bytes())["groups"],manifests()


def proposal(data,cam):
    L,R,q,c=data
    return measure_box_v9(L,R,q,conf_u8=c,**cam,numeric="cached")


def reject_matches(m,shape,original):
    result=measurement_gate(m,shape)
    if original["released"] or (result.get("valid") and m.get("publishable")):
        raise ValueError("not a rejected fit")
    if (original.get("reject")!=result.get("reject_reason") or
        original["veto"]!=m.get("fit",{}).get("veto",[]) or
        [m[k] for k in ("L_mm","W_mm","H_mm")]!=original["dims"]):
        raise ValueError("proposal changed")


def save(p,d):
    with p.open("x",encoding="utf8") as f:
        json.dump(d,f,allow_nan=False,indent=2,default=lambda v:v.tolist())


def prepare():
    groups,index=development()
    STAGE.mkdir(exist_ok=True)
    evidence={}
    for group,(_,items) in index.items():
        for i,item in enumerate(items):
            old=groups[group]["rows"][i]["cached"]
            if old["released"]:continue
            data=inputs(group,i,item)
            target=STAGE/(item["sha256"]+".json")
            if not target.exists():
                m=proposal(data,item["cam"])
                reject_matches(m,data[2].shape,old)
                save(target,m)
            reject_matches(json.loads(target.read_bytes()),data[2].shape,old)
            evidence[item["sha256"]]=sha(target)
        print(group,len(evidence),flush=True)
    if len(evidence)!=46:raise ValueError("rejected fit count")
    manifest=STAGE/"manifest.json"
    if not manifest.exists():save(manifest,evidence)
    if evidence!=json.loads(manifest.read_bytes()):raise ValueError("cache changed")
    print(manifest,sha(manifest))


def checked():
    import contour_crosscheck_v9 as witness
    groups,index=development()
    manifest=STAGE/"manifest.json"
    if sha(manifest)!=STAGE_ID:raise ValueError("training proposal manifest")
    blobs=json.loads(manifest.read_bytes())
    files=[Path(__file__).resolve(),*(ROOT/"software/host_pc"/(s+".py") for s in
        ("contest_locator_v9","contour_crosscheck_v9","workstation_depth_v9"))]
    def hashes():
        return {p.relative_to(ROOT).as_posix():sha(p) for p in files}
    source=hashes()
    results=[]
    for group,(_,items) in index.items():
        for i,item in enumerate(items):
            orig=groups[group]["rows"][i]["cached"]
            if orig["released"]:continue
            p=STAGE/(item["sha256"]+".json")
            if sha(p)!=blobs[item["sha256"]]:raise ValueError("proposal altered")
            m=json.loads(p.read_bytes())
            left,right,q,c=inputs(group,i,item)
            reject_matches(m,q.shape,orig)
            proof=witness.crosscheck((left,right),q,c,item["cam"],m)
            if "valid" in proof or "publishable" in proof:raise ValueError("diagnostic may not release")
            # Scoring is separate and never feeds a label into the check.
            metrics=score(orig,item["info"])
            results.append(dict(group=group,index=i,sha256=item["sha256"],proposal=blobs[item["sha256"]],
                                proof=proof,within=metrics["passed"],z_mm=item["info"]["z"]))
    if source!=hashes() or len(results)!=46:raise ValueError("data changed")
    def summary(rows):
        return dict(rejected=len(rows),within=sum(r["within"] for r in rows),
                    eligible=sum(r["proof"]["eligible"] for r in rows),
                    confirmed=sum(r["proof"]["confirmed"] for r in rows),
                    incorrect=sum(r["proof"]["confirmed"] and not r["within"] for r in rows))
    counts={str(z):summary([r for r in results if r["z_mm"]==z]) for z in (500,1000,2000,3000)}
    counts["total"]=summary(results)
    print(counts)
    return dict(development_only=True,station_policy_changed=False,baseline=DIGEST,manifest=STAGE_ID,
                sources=source,rows=results,counts=counts)


def main():
    p=argparse.ArgumentParser()
    p.add_argument("--prepare",action="store_true")
    p.add_argument("--check",type=Path)
    args=p.parse_args()
    cv2.setNumThreads(1)
    if args.prepare:prepare();return
    result=checked()
    if args.check:
        if result!=json.loads(args.check.read_bytes()):raise ValueError("witness mismatch")
        print("PASS verified diagnostics",sha(args.check))
    else:
        doc=OUT/("fit_witness_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f")+".json")
        save(doc,result)
        print(doc)


if __name__=="__main__":main()
