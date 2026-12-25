"""Input-only VGA TRAIN trial. Never open any other split or read metric labels."""
from dev_pixels import cam_ok,observations,WORK,sha,store,require,INPUT_SHA,time,Path,get
import argparse
from geometry_v11 import plane_mass as v,spatial_proposals,row_modes


def fingerprint():
    return {p.name:sha(p) for p in (Path(__file__),Path(v.__file__),Path(spatial_proposals.__file__),Path(row_modes.__file__))}


def predict(tag):
    dest=WORK/("mass_"+tag+".json")
    require(tag.isalnum() and not dest.exists(),"tag")
    ref=get(WORK/"sceneA.json")["candidates"]
    rows=[]
    code=fingerprint()
    start=time.perf_counter()
    for (i,key,cam,a),r in zip(observations("vga"),ref,strict=True):
        cam_ok(a,cam)
        fields=dict(v.variants(*a[2:]),e93=r["box"]["E93"])
        require(key==r["source"] and i==r["i"],"changed baseline")
        rows.append(dict(i=i,source=key,box=fields))
        if not len(rows)%60:print(len(rows),round(time.perf_counter()-start,2),flush=True)
    require(code==fingerprint() and len(rows)==572,"changed state")
    print("SEALED",store(dest,dict(train_only=True,physical=False,data=INPUT_SHA,candidates=rows,
          code=code,source=sha(Path(__file__))),True))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("tag")
    predict(p.parse_args().tag)
