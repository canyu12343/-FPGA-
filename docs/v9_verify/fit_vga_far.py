"""Single-frame station geometry, only on the paired TRAIN bank. Flat prints have no true height.
Save predictions independently before reading labels for metrics. Never consume holdout inputs.
"""
import os
for k in ("OPENBLAS_NUM_THREADS","MKL_NUM_THREADS","OMP_NUM_THREADS","NUMEXPR_NUM_THREADS"):
    os.environ[k]="1"
from pathlib import Path
from datetime import datetime
import json,argparse
from compare_runtime_fit import score,sources as solver_hashes,ROOT,OUT,cv2,np,measurement_gate,measure_box_v9,reliable,sha
from compare_surface import far_data,far_inputs,SIGNED,sources as controls
HERE=Path(__file__).resolve()


def sources():
    return {**solver_hashes(),**controls(),HERE.relative_to(ROOT).as_posix():sha(HERE)}


def save(path,data):
    with path.open("x",encoding="utf8") as f:
        json.dump(data,f,allow_nan=False,indent=2,default=lambda v:v.tolist())


def masked(i,item):
    L,R,q,c=far_inputs(i,item)
    q=np.where(reliable(q,c),q,65535).astype("<u2")
    if L.shape!=R.shape or L.shape!=c.shape or q.shape!=L.shape or q.shape!=(480,640):raise ValueError("VGA")
    for a in L,R,q,c:a.setflags(write=False)
    return L,R,q,c


def solve(data,cam):
    L,R,q,c=data
    return measure_box_v9(L,R,q,**cam,conf_u8=c,numeric="cached")


def evaluated(m,info):
    decision=measurement_gate(m,(480,640))
    result=dict(solved=bool(m["valid"]),released=bool(decision.get("valid") and m.get("publishable")),
                reject=decision.get("reject_reason"),veto=m.get("fit",{}).get("veto",[]))
    if result["solved"]:
        result["dims"]=[float(m[k]) for k in ("L_mm","W_mm","H_mm")]
    if info["raised"]:result["score"]=score(result,info)
    return result


def summary(rows):
    out={}
    for z in (2000,3000):
        pos=[k for k in rows if k["z"]==z and k["raised"]]
        neg=[k for k in rows if k["z"]==z and not k["raised"]]
        good=lambda k:bool(k.get("score") and k["score"]["passed"])
        out[str(z)]=dict(positive=len(pos),negative=len(neg),solved=sum(k["solved"] for k in pos),
           within=sum(good(k) for k in pos),correct=sum(k["released"] and good(k) for k in pos),
           wrong=sum(k["released"] and not good(k) for k in pos),rejected=sum(not k["released"] for k in pos),
           false_positive=sum(k["released"] for k in neg))
    return out


def audit(base):
    manifest=base/"proposals.json"
    info=json.loads(manifest.read_bytes())
    if info["inputs"]!=SIGNED or info["sources"]!=sources() or len(info["files"])!=80:raise ValueError("model changed")
    rows=[]
    for i,item in enumerate(far_data()):
        masked(i,item)
        key=item["sha256"]
        path=base/(key+".json")
        if sha(path)!=info["files"][key]:raise ValueError("proposal digest")
        row=evaluated(json.loads(path.read_bytes()),item["info"])
        rows.append(dict(index=i,input=key,raised=item["info"]["raised"],z=item["info"]["z"],**row))
    return dict(train_only=True,hardware=False,controls=SIGNED,sources=sources(),proposal_dir=base.name,
                manifest=sha(manifest),rows=rows,summary=summary(rows))


def run():
    sig=sources()
    stamp=datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    base=ROOT/".sim_out/v9"/("vga_fit_"+stamp)
    base.mkdir(exist_ok=False)
    print(base,flush=True)
    files={}
    for i,item in enumerate(far_data()):
        p=base/(item["sha256"]+".json")
        save(p,solve(masked(i,item),item["cam"]))
        files[item["sha256"]]=sha(p)
        if i%10==9:print(datetime.now(),i+1,flush=True)
    if sig!=sources():raise ValueError("source drift")
    save(base/"proposals.json",dict(inputs=SIGNED,sources=sig,files=files))
    result=audit(base)
    p=OUT/("vga_fit_"+stamp+".json")
    save(p,result)
    print(p,sha(p),result["summary"],flush=True)


def validate(path):
    p=Path(path).resolve(strict=True)
    if p.parent!=OUT or not p.name.startswith("vga_fit_") or p.suffix!=".json":raise ValueError("path")
    v=json.loads(p.read_bytes())
    if audit(ROOT/".sim_out/v9"/p.stem)!=v:raise ValueError("receipt mismatch")
    return v


if __name__=="__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--check")
    args=cli.parse_args()
    cv2.setNumThreads(1)
    if args.check:print("PASS inputs, solver, proposals and decisions",validate(args.check)["summary"])
    else:run()
