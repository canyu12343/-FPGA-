"""Evaluate both locators without passing geometry, scenario or group labels."""
from surface_bank import *
from contest_surface_v9 import locate,METHOD,null_ok
from contest_record_v9 import dump
import argparse
SCRIPT=Path(__file__).resolve()
METHODS=("first","candidate")


def hashes():
    paths=[SCRIPT,*[ROOT/"software/host_pc"/(name+".py") for name in
             ("contest_surface_v9","surface_null_v9","contest_locator_v9","contest_thin_surface_v9",
              "tangent_cuboid_v9","udp_contest_v9","silhouette_v71")]]
    return {**dependencies(),**{p.relative_to(ROOT).as_posix():sha(p) for p in paths}}


def validate(pred,cam,size):
    check(pred["ms"]>=0,"time")
    if not pred["found"]:
        check("reason" in pred and "xyz_mm" not in pred,"invalid rejection")
        return
    if "optical" in pred:check(null_ok(pred["optical"]),"flat print")
    x0,y0,x1,y1=pred["box"]
    h,w=size
    X,Y,Z=pred["xyz_mm"]
    check(0<=x0<x1<w and 0<=y0<y1<h and x0-.5<=pred["u"]<=x1+.5 and y0-.5<=pred["v"]<=y1+.5,"out of bounds")
    check(pred["points"]>=12 and Z>0 and abs(pred["u"]-cam["cx"]-cam["fx"]*X/Z)<1.e-5
          and abs(pred["v"]-cam["cy"]-cam["fy"]*Y/Z)<1.e-5,"projection")


def run(previous=None):
    before=hashes()
    rows=[]
    for scope,g,i,z,pair,cam,ref in views():
        row=dict(scope=scope,group=g,index=i,z=z,raised=ref is not None,source=signature(pair))
        for tag,fn in zip(METHODS,(original,locate)):
            if previous is None:pred=json.loads(dump(fn(*pair[2:],cam,pair[:2])))
            else:pred=previous[len(rows)][tag]["prediction"]
            validate(pred,cam,pair[0].shape)
            if tag=="candidate" and pred["found"]:check("optical" in pred,"missing optics")
            row[tag]=dict(prediction=pred,scores=score_one(pred,ref))
        check(row["source"]==signature(pair),"input modified")
        rows.append(row)
        if previous is None and (len(rows)-12)%40==0:print(datetime.now(),len(rows),flush=True)
    check(len(rows)==492 and hashes()==before,"changed comparison")
    return dict(train_only=True,field_verified=False,method=METHOD,sources=before,
                rows=rows,summary=breakdown(rows,METHODS))


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    cli.add_argument("--check",type=Path)
    args=cli.parse_args()
    cv2.setNumThreads(1)
    if args.check:
        path=args.check
        a=json.loads(path.read_bytes())
        check(a==run(a["rows"]),"different scores")
    else:
        path=OUT/("surface_null_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f")+".json")
        print(path,flush=True)
        a=run()
        save(path,a)
    print("PASS",path,sha(path))
    for group in ("wire.all","transfer.all","legacy.all","legacy.white","legacy.far_vga"):
        print(group,*(tuple(m[k] for k in ("localized","n","flat_found","flat","p50_p90_mm","p50_p90_ms"))
                      for m in a["summary"][group].values()))
