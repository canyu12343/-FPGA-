"""Field-only optical replay. No camera, network, learning or raw-data writes.
Use python -s -B. Dev does not open a blind folder. Seal before inspecting blind cases.
"""
import argparse
from collections import Counter
import hashlib
import json
import os
from pathlib import Path
import re
import site
import subprocess
import sys
import time
for k in ("OPENBLAS_NUM_THREADS","MKL_NUM_THREADS","OMP_NUM_THREADS","NUMBA_NUM_THREADS"):
    os.environ[k]="1"
import numpy as np
sys.path.append(site.getusersitepackages())
import cv2
cv2.setNumThreads(1)
ROOT=Path(__file__).resolve().parents[2]
KIT=ROOT/"verification/teammate_field_kit"
RAW=KIT/"captures"
OUT=ROOT/"verification/board_test_kit/results_v9/field"
GEOM=ROOT/"verification/v7_verify/geometry"
sys.path[:0]=list(map(str,(ROOT/"software/host_pc",ROOT/"verification/sim_python",GEOM,KIT)))
import verify_dataset_integrity as audit
from field import replay
import metrology_v6 as joint
import metrology_v7 as live
import metrology_v9 as experimental
from plane_model_v7 import rays_for

# Declared acquisition tiers and separate measured range are kept in every row.
# A sample between tiers gets no claimed pass, but is still listed.
LIMITS={"0.35–0.5m":1.,"1m":1.5,"2m":2.,"3m":3.}
METHODS=("joint_H","v7","v9")
GATED=frozenset(("v7","v9"))
PREFIX={"dev_tune":"box_dev_tune_","empty_ref":"empty_","blind_eval":"box_blind_eval_"}


def tier(z):
    for label,lo,hi in (("0.35–0.5m",350,500),("1m",900,1100),("2m",1800,2200),("3m",2700,3300)):
        if lo<=z<=hi:return label
    return "off_target"


def need(cond,reason):
    if not cond:raise ValueError(reason)


def read(p):
    return json.loads(p.read_text(encoding="utf-8-sig"))


def save(p,d):
    with p.open("x",encoding="utf8") as f:
        json.dump(d,f,ensure_ascii=False,allow_nan=False,indent=2,sort_keys=True)


def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def run_dir(name):
    need(re.fullmatch(r"[A-Za-z0-9_]{1,64}",name),"invalid run name")
    return OUT/name


def folders(held):
    for root in sorted(RAW.glob("boxes_*")):
        if not root.is_dir():continue
        for p in sorted(root.iterdir()):
            if not p.is_dir() or p.name=="manifests":continue
            split=next((k for k,s in PREFIX.items() if p.name.startswith(s)),None)
            need(split is not None,"unknown split folder")
            if split=="blind_eval" and not held:continue
            need(RAW.resolve() in p.resolve().parents and (p/"meta.json").is_file(),"incomplete field case")
            yield p,split


def manifest(held):
    import scipy,numba
    scripts=[Path(__file__),GEOM/"field.py",KIT/"verify_dataset_integrity.py"]
    scripts+=sorted((ROOT/"software/host_pc").glob("*.py"))+sorted((ROOT/"verification/sim_python").glob("*.py"))
    # Calibration revisions are never silently substituted for the original.
    raw=[f for c in RAW.glob("calib_*") for f in c.iterdir() if f.is_file()]
    packets=list(folders(held))
    counts=Counter(s for _,s in packets)
    need(counts["dev_tune"]>0,"no dev_tune capture")
    if held:need(counts["blind_eval"]>0,"no blind_eval capture")
    for p,_ in packets:
        raw.extend(f for f in p.iterdir() if f.is_file())
    need(all(RAW.resolve() in f.resolve().parents for f in raw),"data path escapes capture dir")
    return dict(sources={p.relative_to(ROOT).as_posix():sha(p) for p in scripts},
                inputs={f.relative_to(RAW).as_posix():sha(f) for f in sorted(raw)},
                options=dict(methods=list(METHODS),limits_pct=LIMITS,frac=6,frames=8,
                             stereo="run_stereo_v6 D32 at 160 else D96, mean before rectification"),
                counts=dict(counts),versions=dict(numpy=np.__version__,opencv=cv2.__version__,
                        numba=numba.__version__,scipy=scipy.__version__,python=sys.version))


def seal(folder,tree):
    path=folder/"manifest.json"
    save(path,tree)
    with (folder/"manifest.sha256").open("x",encoding="ascii") as f:
        f.write(sha(path))


def verify(folder,held):
    path=folder/"manifest.json"
    need(sha(path)==(folder/"manifest.sha256").read_text(encoding="ascii").strip(),"broken seal")
    pinned=read(path)
    need(pinned==manifest(held),"solver, environment or capture changed")
    return pinned


def inspect(folder,held):
    report=folder/"CAPTURE_AUDIT_REPORT.md"
    cmd=[sys.executable,"-X","utf8","-s","-B",str(KIT/"verify_dataset_integrity.py"),
         "--cap-root",str(RAW),"--report",str(report)]
    if not held:cmd.append("--dev-only")
    subprocess.run(cmd,check=True,stdout=subprocess.DEVNULL)
    lines=report.read_text(encoding="utf-8-sig").splitlines()
    cal,boxes=audit.audit_captures(RAW,dev_only=not held)
    allowed={(b["root"],x["name"]) for b in boxes for x in b["cases"] if x["ok"]}
    jobs=[]
    seen={}
    for p,split in folders(held):
        need((p.parent.name,p.name) in allowed,"invalid capture, see audit report")
        m=read(p/"meta.json")
        need(split==m["split"],"split mismatch")
        W,H=m["width"],m["height"]
        compatible=[]
        for c in cal:
            a=c["calib"]
            if not a or a.get("verdict")!="PASS" or a.get("image_size")!=[W,H]:continue
            if a.get("swap_lr") is not None and a["swap_lr"]!=m.get("swap_lr"):continue
            if a.get("source_mode","legacy") not in ("legacy",m.get("source_mode")):continue
            if not any(("`"+c["dir"]+"`") in s and "**PASS**" in s for s in lines):continue
            compatible.append(a)
        need(len(compatible)==1,"require one compatible, reviewed calibration per source/resolution")
        # Hash decoded stereo pairs, not the encodings. A duplicated or moved
        # frame must not be seen on both sides of the developer/holdout split.
        ids=set()
        for i in range(8):
            token=hashlib.sha256()
            for e in "LR":
                im=cv2.imread(str(p/f"{e}_{i:02}.png"),0)
                token.update(im.tobytes())
            value=token.hexdigest()
            need(value not in seen or seen[value]==p,"same pair in multiple cases")
            seen[value]=p
            ids.add(value)
        if (split=="blind_eval")==held:jobs.append((p,split,compatible[0],ids))
    need(jobs,"no field inputs")
    return jobs


def reserve(folder,jobs):
    # Reserve each pair before inference. Renaming, recompression and a
    # different batch name cannot reset the held evaluation counter.
    ledger=OUT/"_consumed_pairs"
    ledger.mkdir(exist_ok=True)
    tokens=sorted({k for _,_,_,ids in jobs for k in ids})
    need(all(not (ledger/k).exists() for k in tokens),"blind pair already consumed")
    with (folder/"started.txt").open("x",encoding="utf8") as mark:mark.write(str(time.time()))
    for t in tokens:
        with (ledger/t).open("x",encoding="ascii") as f:
            f.write(sha(folder/"manifest.json"))


def desk(data):
    l,r,q,cam=data
    d,valid,_,weights=joint.canonicalize_pair(q,6,cam["d_cx"],cam["conf_u8"],True)
    valid&=(cam["conf_u8"]&16)==0
    rays=rays_for(d.shape,*(cam[k] for k in ("fx","fy","cx","cy")))
    fb=cam["fx"]*cam["baseline_mm"]
    valid&=(d>fb/12000)&(d<fb/120)
    model=live.select_support_plane(rays,d,valid,weights,fb)
    return dict(normal=model["n"].tolist(),pitch_deg=float(np.rad2deg(np.arcsin(abs(model["n"][2])))),
                plane_d_mm=float(model["d"]),support_px=int(model["mask"].sum()),noise_px=float(model["noise"]))


def infer(data,key):
    l,r,q,cam=data
    if key=="empty_ref":return desk(data)
    if key=="joint_H":
        res=joint.measure_box_v6(l,r,q,**cam,mode="joint_H",z_min_mm=120,z_max_mm=4500)
    elif key=="v7":
        res=live.measure_box_v7(l,r,q,**cam)
    elif key=="v9":
        res=experimental.measure_box_v9(l,r,q,**cam)
    else:raise ValueError("unexpected solver")
    if not res["valid"]:return dict(reject=res["reject_reason"])
    dims=np.array([res[k] for k in ("L_mm","W_mm","H_mm","volume_mm3")])
    need(np.isfinite(dims).all() and min(dims)>0,"bad dimensions")
    released=res.get("publishable")
    if key in GATED:need(isinstance(released,(bool,np.bool_)),"missing publication decision")
    return dict(pred=dims.tolist(),publishable=bool(released) if key in GATED else None,
                veto=res.get("fit",{}).get("veto",[]),route=res.get("route","standard"),
                plane_n=np.asarray(res["plane_n"]).tolist())


def score(jobs,folder):
    rows=[]
    with (folder/"scenes.jsonl").open("x",encoding="utf8") as stream:
        for p,split,cal,_ in jobs:
            keys=("empty_ref",) if split=="empty_ref" else METHODS
            try:
                data=replay(p,cal,tuple(cal["image_size"]))
                # The three solvers receive the same immutable sensor arrays.
                for image in (*data[:3],data[3].get("conf_u8")):
                    if isinstance(image,np.ndarray):image.flags.writeable=False
            except Exception as e:
                data=None
                failure=f"stereo:{type(e).__name__}:{e}"
            outputs={}
            for k in keys:
                try:
                    outputs[k]=infer(data,k) if data is not None else dict(reject=failure)
                except Exception as e:
                    outputs[k]=dict(reject=f"geometry:{type(e).__name__}:{e}")
            # Targets never enter replay, rectification or the solver.
            m=read(p/"meta.json")
            for key,out in outputs.items():
                z=m["dist_true_mm"]
                row=dict(case=p.relative_to(RAW).as_posix(),split=split,method=key,
                         source=m.get("source_mode"),ae=m.get("ae_locked_all"),skew=m.get("skew_ms_median"),
                         size=cal["image_size"],distance_mm=z,tier=tier(z),
                         light=m.get("light"),material=m.get("surface_type"),**out)
                if split!="empty_ref":
                    a,b,h=(float(m["ruler_gt_mm"][k]) for k in "LWH")
                    gt=[max(a,b),min(a,b),h,a*b*h]
                    row.update(gt=gt,pass_all=False)
                    if "pred" in row:
                        err=100*(np.asarray(row["pred"])/gt-1)
                        row["errors"]=err.tolist()
                        if row["tier"] in LIMITS:row["pass_all"]=bool(max(abs(err))<LIMITS[row["tier"]])
                print(json.dumps(row,ensure_ascii=False,allow_nan=False),file=stream,flush=True)
                rows.append(row)
    groups={}
    for key in METHODS:
        for label in (*LIMITS,"off_target"):
            sub=[r for r in rows if r["method"]==key and r["tier"]==label]
            errs=[r["errors"] for r in sub if "errors" in r]
            released=[r for r in sub if r.get("publishable") is True]
            good=sum(r["pass_all"] for r in released)
            groups[key+"/"+label]=dict(n=len(sub),numeric=len(errs),
                rejects=dict(Counter(r["reject"] for r in sub if "reject" in r)),
                raw_pass=sum(r["pass_all"] for r in sub) if label in LIMITS else None,
                released=len(released) if key in GATED else None,
                release_pct=100*len(released)/len(sub) if key in GATED and sub else None,
                gated_pass=good if key in GATED and label in LIMITS else None,
                false_release=len(released)-good if key in GATED and label in LIMITS else None,
                abs_p50_p90_pct=np.percentile(np.abs(errs),[50,90],axis=0).tolist() if errs else None)
    groups["empty_ref"]=[{k:r[k] for k in ("case","pitch_deg","normal","noise_px","support_px","reject") if k in r}
                         for r in rows if r["method"]=="empty_ref"]
    save(folder/"summary.json",groups)
    print(json.dumps(groups,ensure_ascii=False))


def execute(phase,name,dev=None):
    folder=run_dir(name)
    held=phase!="dev"
    if phase=="score":
        pinned=verify(folder,True)
        need(not (folder/"started.txt").exists(),"held evaluation already started")
        need((folder/"blind.ready").read_text(encoding="ascii")==sha(folder/"manifest.json"),"not sealed")
    else:
        if held:
            need(dev is not None,"supply --dev-run from the approved development batch")
            prior=run_dir(dev)
            verify(prior,False)
            need((prior/"complete.json").is_file(),"unfinished development evidence")
            for fn,h in read(prior/"complete.json").items():need(sha(prior/fn)==h,"development evidence changed")
        pinned=manifest(held)
        folder.mkdir(parents=True,exist_ok=False)
        seal(folder,pinned)
        if held:
            save(folder/"approved_dev.json",dict(name=dev,sha256=sha(prior/"manifest.json")))
            with (folder/"blind.ready").open("x",encoding="ascii") as f:f.write(sha(folder/"manifest.json"))
            print("sealed before held inspection",sha(folder/"manifest.json"))
            return
    jobs=inspect(folder,held)
    verify(folder,held)
    if held:reserve(folder,jobs)
    score(jobs,folder)
    verify(folder,held)
    save(folder/"complete.json",{f:sha(folder/f) for f in ("CAPTURE_AUDIT_REPORT.md","manifest.json",
                                                         "scenes.jsonl","summary.json")})


if __name__=="__main__":
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("phase",choices=("dev","freeze","score"))
    ap.add_argument("run")
    ap.add_argument("--dev-run")
    args=ap.parse_args()
    execute(args.phase,args.run,args.dev_run)

