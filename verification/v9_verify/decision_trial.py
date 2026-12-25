"""Evaluate one registered release policy without re-fitting, on pinned development predictions."""
from crease_trial import dataset,hashes as original,describe,PINNED
from quality_bank import Path,sha,ROOT,OUT,sets,counts,datetime,json,save,row
from contest_decision_v9 import decide,verify,POLICY
from collections import Counter
import argparse

HERE=Path(__file__).resolve()
SEAMS=OUT/"crease_20261220_182222_308709.json"
SEAL="25de1d72c478d316a8aeb7bed255bb7ff8b1a4c4bed850a91e94277480a70e09"


def hashes():
    p=[HERE,ROOT/"software/host_pc/contest_decision_v9.py"]
    return {**original(),**{f.relative_to(ROOT).as_posix():sha(f) for f in p}}


def infer(m,stage,cam):
    # All inputs are observed or fixed camera values only. The legacy images
    # here are all at least VGA, the only shape-dependent check is >=480.
    try:
        pose,proof=decide(m,stage,cam,(480,640))
    except ValueError as e:
        return None,dict(reason=str(e))
    if pose:
        dims=[pose[k] for k in ("L_mm","W_mm","H_mm")]
        verify(proof,dims,cam)
    return pose,proof


def run():
    if sha(SEAMS)!=SEAL:raise ValueError("changed crease trial")
    start=hashes()
    rows=[]
    for (item,m,stage),seam in zip(dataset(),json.loads(SEAMS.read_bytes())["rows"],strict=True):
        pose,evidence=infer(m,stage,item["cam"])
        old=row(item,m)
        if old["input"]!=seam["input"]:raise ValueError("wrong observation")
        if pose and not old["released"]:raise ValueError("bypassed baseline veto")
        proposal=describe(stage["q"] if pose else None,item["info"])
        a=seam["alg"]
        # Not used for measurement. Track how much of the candidate set
        # has two distinct binocular roof seams for future development.
        twin=bool(a.get("q") and len(a["proof"]["shared"])>=2)
        rows.append(dict(old,proposed=proposal,decision=evidence,two_creases=twin,
                         shadow_match=bool(twin and seam["candidate"].get("score",{}).get("passed"))))
    if len(rows)!=360 or len({r["input"] for r in rows})!=360 or start!=hashes():
        raise ValueError("incomplete")
    stats={}
    for group,data in sets(rows):
        newest=[dict(t,score=t["proposed"].get("score")) for t in data]
        stats[group]=dict(before=counts(data,lambda t:t["released"]),
                          after=counts(newest,lambda t:t["proposed"]["solved"]),
                          shadow_only=[sum(r["two_creases"] for r in data),sum(r["shadow_match"] for r in data)],
                          rejects=dict(Counter(t["decision"]["reason"] for t in data if "reason" in t["decision"])))
    return dict(policy=POLICY,train_only=True,field_verified=False,desk=PINNED,creases=SEAL,
                sources=start,summary=stats,rows=rows)


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    cli.add_argument("--check")
    args=cli.parse_args()
    report=run()
    if args.check:
        file=Path(args.check)
        if json.loads(file.read_bytes())!=report:raise ValueError("result mismatch")
    else:
        file=OUT/("decision_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f")+".json")
        save(file,report)
    print("PASS decision",file,sha(file))
    print(report["summary"]["all"])
    for g in ("near_vga","photo","texture","far_vga","carton","white"):
        print(g,report["summary"][g]["after"])

