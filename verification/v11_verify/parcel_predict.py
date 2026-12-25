"""Compare parcel solvers using only verified synthetic development pixels."""
from facet_predict import (get,acquire,require,sha,Path,argparse,SIZE,restore,versions,
                         original_pins,intake,store,cv2,np,m,plan,table_native,native)
from geometry_v11 import carton_now,parcel_native,parcel_route
from upright_survey import versions as current
import time

NAMES=("python","ridge","lid","folds","midpoint","joint","boundary","route")


def comparisons(meta,raw):
    data=carton_now.decoded(raw)
    values={}
    for k,name in enumerate(NAMES):
        t=time.perf_counter()
        if k==0:v=carton_now.analyze(meta,data)
        elif name=="route":v=parcel_route.solve(meta,raw)
        else:v=parcel_native.analyze(meta,raw,k-1)
        values[name]=dict(v,ms=1000*(time.perf_counter()-t),
                           inherited_dimensions=False,accuracy_verified=False)
    return values


def pins():
    files=[Path(__file__),Path(carton_now.__file__),Path(parcel_native.__file__),Path(parcel_route.__file__),
           parcel_native.SOURCE,parcel_native.MODULE]
    return dict(context=original_pins(),solver=current(),added={p.name:sha(p) for p in files})


def output(root,k,label):
    require(label.isalnum(),"label")
    return root/("parcel_%s_%02d.json"%(label,k))


def run(series,label,groups):
    cv2.setNumThreads(1)
    require(parcel_native.attach(),"kernels")
    root,geom,proof=acquire(series)
    frozen=pins()
    for k in groups:
        require(0<=k<SIZE[series],"index")
        path=output(root,k,label)
        streams=intake(root,proof,k,series)
        if path.exists():
            prev=get(path)
            require(prev["pins"]==frozen and prev["streams"]==versions(streams),"ledger conflict")
            continue
        rows=[]
        for _,cases in plan(series,k):
            for g,i in cases:
                f=restore(root/("group_%02d"%g),streams[g][0][i],geom)
                geom.identity(f)
                cert=f["certificate"]
                meta=dict(dim=m.describe(f)["dim"],cam=m.camera(geom),loc_ok=cert["loc_ok"],loc_error=cert["loc_error"])
                values=comparisons(meta,f["raw"])
                rows.append(dict(group=g,index=i,frame=m.identity(f),values=values))
        require(frozen==pins(),"changed algorithm")
        print("SEALED",series,k,store(path,dict(development=True,physical=False,rows=rows,
              streams=versions(streams),pins=frozen),True),flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("series",choices=SIZE)
    p.add_argument("label")
    p.add_argument("--groups",type=int,nargs="+",required=True)
    run(**vars(p.parse_args()))
