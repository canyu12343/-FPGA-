"""Profile current-frame table detector policies on the sealed VGA training set only."""
from dev_pixels import (cam_ok,observations,WORK,sha,store,require,INPUT_SHA,time,Path,get,np,stamp_sources)
from geometry_v11 import desk_position as desk
import argparse

MODES=("dominant","checked","local","full")


def fingerprint():
    return {**stamp_sources(),**{p.name:sha(p) for p in
                    (Path(__file__),Path(desk.__file__),Path(desk.m.__file__))}}


def run(tag):
    path=WORK/("desk_"+tag+".json")
    require(tag.isalnum() and not path.exists(),"run")
    rows=[]
    version=fingerprint()
    for i,key,cam,a in observations("vga"):
        cam_ok(a,cam)
        obs={}
        for j in range(len(MODES)):
            method=MODES[(j+i)%len(MODES)]
            t=time.perf_counter()
            obs[method]=desk.position(a,cam,method)
            obs[method]["ms"]=1.e3*(time.perf_counter()-t)
        rows.append(dict(i=i,key=key,outputs=obs))
        if not len(rows)%40:print("frames",len(rows),flush=True)
    require(version==fingerprint() and len(rows)==572,"source drift")
    print("SEALED",store(path,dict(data=INPUT_SHA,train_only=True,physical=False,source=version,
                 kernels=bool(desk.surface_ops_v9.native()),rows=rows),True))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("tag")
    run(p.parse_args().tag)
