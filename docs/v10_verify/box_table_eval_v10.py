"""Plane-supported *relative* estimation on training-only camera pairs.
The scorer, executed separately, owns all scene metadata and dimensions.
"""
from box_depth_eval_v10 import (sources,frames,inputs,headroom,stamp,get,store,OUT,face,np,sys,time,require,BANK)
from geometry_v10 import box_table_v10 as table
from pathlib import Path
import hashlib
def lineage():
    h=lambda f:hashlib.sha256(f.read_bytes()).hexdigest()
    root=Path(table.__file__).resolve().parents[1]
    extra=("rigid_stereo_fit_v9","rigid_kernels_v9","desk_registration_v9","silhouette_seed_v10",
           "mixed_panel_v9","outline_statistics_v9","face_bundle_v10","visible_faces_v9","geometry_v10/profiled_panels")
    return dict(sources(),harness=h(Path(__file__)),dependencies={x:h(root/(x+".py")) for x in extra})
DEV_PAIR=table.sup.Lens(586.,586.,317.75,241.5,.1875)
def run(light,method,profile="dev",mode="base"):
    require(mode in ('base','static'), 'variant')
    require(profile in ("nominal","dev"),"projection")
    cam=DEV_PAIR if profile=="dev" else table.sup.NOMINAL
    require(face.native.attach(),"kernel")
    files=lineage()
    path=OUT/("boxtable_"+stamp()+".json")
    print(path.stem,light,method,flush=True)
    rows=[]
    for entry,a,b,q,c in frames(light,method):
        headroom()
        g,left,right,dim=inputs(a,b,q,c)
        start=time.perf_counter()
        data=table.estimate(g,left,right,cam=cam,full=(a,b,q,c) if mode=='static' else None) if not dim else dict(reason="underexposed")
        rows.append(dict(j=entry["j"],key=entry["key"],stim=entry["sensor"],ms=round(1000*(time.perf_counter()-start),3),
                    count=int((g!=0).sum()),**data))
    require(files==lineage() and len(rows)==80,"count or source changed")
    art=dict(synthetic=True,train=True,camera=vars(cam),variant=mode,input=BANK,physical=False,method=method,exposure=light,rows=rows,sources=files)
    print("COMMIT",path.stem,store(path,art),"ms",np.percentile([r["ms"] for r in rows],[50,95]).round(2),flush=True)
if __name__=="__main__":run(*sys.argv[1:])
