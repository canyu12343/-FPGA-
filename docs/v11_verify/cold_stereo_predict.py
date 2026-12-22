"""Compare two independent cold-start methods on exactly the same DEV exposures.

No prior frame, empty desk, target dimensions, scores or segmentation labels.
Use only the 4 explicitly generated RTL development streams already verified
by parcel_predict, with the same input schedule as the fixed-bench experiment.
"""
from parcel_predict import (get,acquire,require,sha,Path,argparse,SIZE,restore,versions,
         intake,store,cv2,np,m,plan,table_native,native,time,output as old,pins as locked)
from support_predict import version
from geometry_v11 import support_views as model,recovery_policy as policy


def pins():
    return dict(parent=locked(),support=version(),predict=sha(Path(__file__)),
                policy=sha(Path(policy.__file__)))


def output(root,k,label):
    require(label.isalnum(),"new run label")
    return root/("cold_stereo_%s_%02d.json"%(label,k))


def sources(root,proof,series,k):
    path=old(root,k,"F")
    baseline=get(path)
    streams=intake(root,proof,k,series)
    require(baseline["development"] and not baseline["physical"] and
            baseline["pins"]==locked() and baseline["streams"]==versions(streams),"unsealed input")
    return streams,baseline["rows"],sha(path)


def compare(data,cam,index):
    methods={}
    for i in range(len(model.METHODS)):
        key=model.METHODS[(index+i)%len(model.METHODS)]
        cv2.setRNGSeed(472)
        np.random.seed(472)
        start=time.perf_counter()
        v=model.trial(data,cam,key)
        if v.get("box"):
            require(policy.checked(v) and not v["box"]["accuracy_verified"] and
                    v["surface"]["found"],"unverified depth")
        methods[key]=dict(v,ms=1.e3*(time.perf_counter()-start))
    return methods


def run(series,label,groups):
    cv2.setNumThreads(1)
    require(native.attach() and table_native.attach(),"kernels")
    root,geom,proof=acquire(series)
    frozen=pins()
    for k in groups:
        require(0<=k<SIZE[series],"unknown group")
        path=output(root,k,label)
        streams,baseline,source=sources(root,proof,series,k)
        if path.exists():
            data=get(path)
            require(data["pins"]==frozen and data["parent"]==source,"input change")
            continue
        rows=[]
        cases=[v for _,cases in plan(series,k) for v in cases]
        for (g,i),before in zip(cases,baseline,strict=True):
            f=restore(root/("group_%02d"%g),streams[g][0][i],geom)
            geom.identity(f)
            require(before["frame"]==m.identity(f) and (g,i)==(before["group"],before["index"]),
                    "mixed source exposure")
            methods=compare(m.planes(f),m.camera(geom),g+i)
            rows.append(dict(group=g,index=i,frame=before["frame"],values=methods))
        require(frozen==pins(),"algorithm changed")
        print("SEALED",series,k,store(path,dict(development=True,physical=False,parent=source,
                 pins=frozen,streams=versions(streams),rows=rows),True),flush=True)


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    cli.add_argument("series",choices=SIZE)
    cli.add_argument("label")
    cli.add_argument("--groups",nargs="+",type=int,required=True)
    run(**vars(cli.parse_args()))
