"""Compare estimators on the exact same eight-frame average raw train pairs."""
from paired_v9 import observations,ROOT,OUT,Path,save,sha,np,json,measure,score
from placement_burst import BASE
import argparse,psutil,time,shutil,cv2
from projected_trial import predict


def packets(group,experiment):
    assert experiment.isalnum()
    d=BASE/f"{experiment}_{group}"
    pin=json.loads((d/"complete.json").read_text())
    assert pin["n"]==80 and pin["records"]==sha(d/"progress.jsonl") and pin["sources"]==sha(d/"sources.json")
    records=list(map(json.loads,(d/"progress.jsonl").read_text().splitlines()))
    if len(records)!=80:raise ValueError("manifest gap")
    for (orig,_,info),rec in zip(observations(group),records):
        ix=rec["index"]
        file=d/f"pair_{ix:03d}.npz"
        if info["index"]!=ix or sha(file)!=rec["sha"] or info["source"]!=rec["source"]:
            raise RuntimeError("burst mismatch")
        with np.load(file,allow_pickle=False) as pack:
            l,r,q,c=[pack[k] for k in ("left","right","q","conf")]
        for v in (l,r,q,c):v.flags.writeable=False
        params=dict(orig[3],conf_u8=c)
        a=[x for x in rec["samples"] if x["region"]=="box" and x["subset"]=="valid"][0]
        yield (l,r,q,params),dict(info,burst=rec["sha"],motion_diff=rec["motion_diff"],
                                  mae=a.get("mae"),fraction=a["used"]/a["pixels"])


def snapshot():
    paths=[Path(__file__),Path(__file__).with_name("paired_v9.py"),Path(__file__).with_name("projected_trial.py")]
    paths+=sorted((ROOT/"software/host_pc").glob("*.py"))
    return {f.relative_to(ROOT).as_posix():sha(f) for f in paths}


def run(name,group,experiment,methods):
    assert name.isalnum()
    dst=OUT/f"burst_{name}_{group}"
    dst.mkdir()
    before=snapshot()
    save(dst/"sources.json",dict(sources=before,methods=methods,group=group,experiment=experiment))
    for s in before:
        if s.endswith("v9.py") or s.startswith("verification/"):shutil.copyfile(ROOT/s,dst/Path(s).name)
    result={m:np.zeros(5,dtype=int) for m in methods}
    start=time.monotonic()
    with (dst/"scenes.jsonl").open("x",encoding="utf8") as output:
        for packet,meta in packets(group,experiment):
            while psutil.virtual_memory().available<1270*1024**2:time.sleep(5)
            pending=[]
            for key in methods:
                t=time.monotonic()
                if key=="projection":
                    try:out=predict(packet,"facettop")
                    except (ValueError,cv2.error,np.linalg.LinAlgError) as error:
                        out=dict(valid=False,release=False,reason=str(error))
                    out.update(method=key,ms=(time.monotonic()-t)*1000)
                else:out=measure(packet,None,key)
                pending.append(out)
            for row in pending:
                item=score(row,meta)
                result[item["method"]]+=[1,item["valid"],item["passed"],item["release"],
                                          item["release"] and not item["passed"]]
                print(json.dumps(item,allow_nan=False,default=lambda v:v.tolist()),file=output,flush=True)
            if meta["index"]%8==7:print(group,result,round(time.monotonic()-start,1),flush=True)
    if snapshot()!=before:raise RuntimeError("sources drift")
    save(dst/"complete.json",dict(counts={k:v.tolist() for k,v in result.items()},records=sha(dst/"scenes.jsonl"),
                                 sources=sha(dst/"sources.json")))

if __name__=="__main__":
    ap=argparse.ArgumentParser()
    ap.add_argument("name")
    ap.add_argument("groups",nargs="+",choices=("white","carton"))
    ap.add_argument("--input",default="mean01")
    ap.add_argument("--methods",nargs="+",choices=("m","projection","joint_H","v7"),default=["m","projection"])
    a=ap.parse_args()
    psutil.Process().nice(psutil.BELOW_NORMAL_PRIORITY_CLASS)
    for g in a.groups:run(a.name,g,a.input,a.methods)
