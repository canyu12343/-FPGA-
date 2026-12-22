"""Compare sealed reference-less and optional-background static reconstructions."""
import argparse
from collections import Counter
from pathlib import Path
from development_bench import predict,score,path,get
from geometry_v11 import measure
from geometry_v11.quality import static_review
from geometry_v11.optics import native

METHODS=("initial","review","combined","reference")
PREFIX="six_planes"


def files():
    pkg=Path(static_review.__file__).parent
    return [Path(__file__),native.SO,native.SOURCE,*[pkg/f for f in (
        "slabs.py","static_review.py","visibility.py","photo_bundle.py","silhouette.py")],
        *Path(native.__file__).parent.glob("*.py")]


def compare(frames,cam,prior):
    def trial(model):
        try:
            return static_review.solve(frames,cam,prior["floor"],model)
        except measure.NUMERIC as exc:
            return dict(reason=str(exc)[:72])
    a=prior["unassisted"]
    b=prior["combined"]
    return dict(initial=a,review=trial(a),combined=b,reference=trial(b))


if __name__=="__main__":
    cmd=argparse.ArgumentParser()
    cmd.add_argument("--score")
    args=cmd.parse_args()
    name=args.score or predict(PREFIX,METHODS,compare,files())
    score(PREFIX,METHODS,name,files())
    rows=get(path(name))["rows"].values()
    for method in ("review","reference"):
        print(method,dict(Counter(row[method].get("review",{}).get("reason",
              "applied" if "dims" in row[method] else "withheld") for row in rows)))
