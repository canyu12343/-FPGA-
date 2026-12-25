"""Cache the station's original raw proposals. Only TRAIN/pack01 is reachable.
The renderer also contains an exact map, which must never be loaded here.
"""
from fit_vga_far import ROOT,OUT,Path,datetime,sha,save,solve,reliable,np,cv2,json,sources as frozen
import argparse
PACK=ROOT/".sim_out/v9/pose_train/pack01"
DESIGN="c52accdb41c1b5364502442690ae738ac8497d5a1f747bee2d6b9dec91cb7e7d"
INPUTS="817d9dd496099b914063c4682e3e62bd0697ad03dc3615073d08489612a7da6c"
TRAIN=ROOT/"datasets_external/CubeRefine-R-CNN/data/train"
HERE=Path(__file__).resolve()


def roster():
    if sha(PACK/"design.json")!=DESIGN or sha(PACK/"progress.jsonl")!=INPUTS:raise ValueError("training inputs")
    plan=json.loads((PACK/"design.json").read_bytes())
    data=[json.loads(s) for s in (PACK/"progress.jsonl").read_bytes().splitlines()]
    ids={p.parent.name for p in TRAIN.glob("*/annotations.json") if p.resolve().is_relative_to(TRAIN.resolve())}
    if len(data)!=160 or len(ids)!=10 or len(plan["training"])!=80:raise ValueError("shape roster")
    files={(v["look"],v["index"]):v for v in data}
    rows=[]
    for group in ("carton","white"):
        for i,meta in enumerate(plan["training"]):
            look=files[group,i]
            if meta["sample"] not in ids or look["filename"]!=f"{group}_{i:03d}.npz":raise ValueError("not train")
            info=dict(scene=meta["sample"],pitch=meta["pitch"],yaw=meta["yaw"],z=meta["z"],truth=meta["dims"],raised=True)
            rows.append(dict(group=group,index=i,sha256=look["sha"],file=look["filename"],cam=meta["cam"],info=info))
    return rows


def inputs(item):
    path=PACK/item["file"]
    if path.parent!=PACK or sha(path)!=item["sha256"]:raise ValueError("pose data")
    with np.load(path,allow_pickle=False) as pack:
        l,r,q,c=[pack[k] for k in ("left","right","q","conf")]
    q=np.where(reliable(q,c),q,65535).astype("<u2")
    for a in l,r,q,c:a.flags.writeable=False
    return l,r,q,c


def sources():return {**frozen(),HERE.relative_to(ROOT).as_posix():sha(HERE)}


def run():
    sig=sources()
    base=PACK.parent/("measured_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
    base.mkdir()
    print(base,flush=True)
    files={}
    for j,item in enumerate(roster(),1):
        p=base/(item["sha256"]+".json")
        save(p,solve(inputs(item),item["cam"]))
        files[item["sha256"]]=sha(p)
        if j%20==0:print(datetime.now(),j,flush=True)
    if sig!=sources():raise ValueError("source changed")
    p=base/"proposals.json"
    save(p,dict(design=DESIGN,inputs=INPUTS,sources=sig,files=files))
    print("PASS TRAIN proposals",p,sha(p),flush=True)


def read_bank(base):
    p=base/"proposals.json"
    if base.resolve().parent!=PACK.parent or not base.name.startswith("measured_"):raise ValueError("bad bank")
    desc=json.loads(p.read_bytes())
    if desc["sources"]!=sources() or desc["design"]!=DESIGN or desc["inputs"]!=INPUTS or len(desc["files"])!=160:
        raise ValueError("stale bank")
    for item in roster():
        key=item["sha256"]
        path=base/(key+".json")
        if desc["files"][key]!=sha(path) or sha(PACK/item["file"])!=key:raise ValueError("stale proposal")
        yield item,json.loads(path.read_bytes())


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("--check")
    args=parser.parse_args()
    cv2.setNumThreads(1)
    if args.check:
        n=sum(1 for _ in read_bank(PACK.parent/args.check))
        print("PASS signed TRAIN proposals",n)
    else:run()
