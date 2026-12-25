"""Recompute masked predictions, accepted errors, and abstentions from frozen train-only proposals."""
from quality_bank import *
from contest_precision_v9 import screen
import argparse


def run():
    p=Path(__file__).resolve()
    def hashes():return {**sources(),p.relative_to(ROOT).as_posix():sha(p),
                         "software/host_pc/contest_precision_v9.py":sha(ROOT/"software/host_pc/contest_precision_v9.py")}
    start=hashes()
    rows=[]
    for item,m in observations():
        check=screen(m,(480,640))
        r=row(item,m)
        if not r["released"] and not check.get("reason"):raise ValueError("bypassed original veto")
        rows.append(dict(r,check=check))
    if hashes()!=start or len(rows)!=360 or len({t["input"] for t in rows})!=360:raise ValueError("incomplete")
    summary={}
    for name,group in sets(rows):
        summary[name]=dict(original=counts(group,lambda r:r["released"]),
                           joint=counts(group,lambda r:"reason" not in r["check"]))
    return dict(train_only=True,physical=False,proposals=metadata(),sources=start,rows=rows,summary=summary)


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    cli.add_argument("--check")
    a=cli.parse_args()
    cv2.setNumThreads(1)
    result=run()
    if a.check:
        target=Path(a.check)
        if json.loads(target.read_bytes())!=result:raise ValueError("changed precision receipt")
    else:
        target=OUT/("precision_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f")+".json")
        save(target,result)
    print("PASS paired decisions",target,sha(target))
    for k in ["near_vga","photo","texture","far_vga","carton","white","all"]:
        fmt=lambda v:"%s/%s/%s flat:%s"%(v["correct"],v["wrong"],v["rejected"],v["flat_accepted"])
        print(k,*(fmt(r) for r in result["summary"][k].values()))
