"""Show measured bench optical ratios after a sealed comparison. No image read."""
from pathlib import Path
import re
import argparse
from development_bench import path,sha,get,require,np


def report(name,digest):
    require(re.fullmatch(r"single_wall_comparison_\d{8}_\d{6}_\d{6}\.json",name),"comparison")
    table=path(name)
    require(sha(table)==digest,"comparison changed")
    doc=get(table)
    src=doc["sources"]
    require(doc["development_only"] and not doc["blind_opened"] and
            not doc["accuracy_verified"],"unapproved data")
    tag=src["prediction"]
    require(re.fullmatch(r"single_wall_fit_\d{8}_\d{6}_\d{6}\.json",tag),"prediction")
    prediction=path(tag)
    require(sha(prediction)==src["prediction_sha"],"fit changed")
    fit=get(prediction)
    seal=get(path(Path(tag).stem+".seal.json"))
    require(fit["development_only"] and not fit["blind_opened"] and
            seal==dict(methods=fit["methods"],sha256=src["prediction_sha"]),"fit boundary")
    require(len(doc["rows"])==21 and len(fit["rows"])==27,"missing observations")
    for r in sorted(doc["rows"],key=lambda a:(a["partition"],a["tier_mm"])):
        b=fit["rows"][r["id"]]["review"]
        print(r["partition"],r["tier_mm"],end=" ")
        if "dims" not in b:
            print(b["reason"])
            continue
        print("H",round(b["dims"][2],1),end=" ")
        for face in b["diagnostic"]:
            info=face.get("optical")
            label=face.get("reason","passed" if face["accepted"] else "not accepted")
            print(label,end=" ")
            if info is not None:
                aspect=np.array([p[0] for p in info["aspect_optical"]])
                require(aspect.shape==(2,) and np.isfinite(aspect).all(),"missing aspect")
                print(np.round(aspect,4),end=" ")
        print()


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("comparison")
    p.add_argument("sha")
    args=p.parse_args()
    report(args.comparison,args.sha)
