"""Use the rectified synthetic matching rig, followed by independent later frames."""
import argparse
from pathlib import Path
from static_review_score import files,static_review
from geometry_v11.joint import current
from geometry_v11.optics import bootstrap
from room_verify import trial_path,run


def prime(first,cam):
    start=bootstrap.initialize(first,cam)
    data=start.result
    model=static_review.solve(first,cam,data["floor"],data["unassisted"])
    result=dict(data,unassisted=model)
    if "dims" not in model:return None,result
    ev=start.evidence
    engine=current.Refit(start.chart,ev.eyes,*ev.observed,model)
    return engine,result


if __name__=="__main__":
    ap=argparse.ArgumentParser()
    ap.add_argument("build")
    ap.add_argument("series")
    args=ap.parse_args()
    run(trial_path(args.build),args.series,prime,[Path(__file__),*files()],"six_planes")
