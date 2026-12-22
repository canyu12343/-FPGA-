"""Predeclare experimental branches before evaluating the public development ledger."""
import argparse
from pathlib import Path
from development_bench import predict,score
from geometry_v11 import measure
from geometry_v11.optics import adjust,edgels,evidence,native
from geometry_v11.field_lab import solve


METHODS = ("baseline","merged_lines","level_lock","verticals","checked")
PREFIX = "upright"


def files():
    pkg = Path(native.__file__).parent
    paths = [pkg/(k+".py") for k in ("__init__","adjust","anchor","bootstrap","edgels","evidence",
                                      "native","projective","rim","support","vanishing")]
    return paths+[Path(__file__),native.SOURCE,native.SO,pkg.parent/"joint/current.py"]


def run(frames,cam,prior):
    results = dict(baseline=prior["unassisted"])
    if "dims" in results["baseline"]:
        ev = native.Evidence(frames)
        floor = prior["floor"]
        chart = native.Chart((floor["normal"],floor["height_mm"]),cam)

        def refinement(level):
            return adjust.run(chart,ev.eyes,*ev.observed,results["baseline"],
                              edges=edgels.extract,level=level)

        results["merged_lines"] = solve.shot(lambda:refinement(.007))
        results["level_lock"] = solve.shot(lambda:refinement(.00001))
    else:
        results.update(merged_lines=dict(reason="no_seed"),level_lock=dict(reason="no_seed"))
    try:
        independent = evidence.inspect(frames,cam)
        results["checked"] = independent.model
        results["verticals"] = independent.primary or dict(reason="no_unique_solution")
        results["proof"] = independent.evidence
    except measure.NUMERIC as exc:
        results["checked"] = results["verticals"] = dict(reason=str(exc))
    return results


if __name__=="__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--score")
    args = parser.parse_args()
    if args.score:
        score(PREFIX,METHODS,args.score,files())
    else:
        predict(PREFIX,METHODS,run,files())
