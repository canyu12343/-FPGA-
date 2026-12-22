"""Paired optical and depth proposals on frozen, unlabelled RTL development data."""
from facet_predict import (get,acquire,require,sha,Path,argparse,SIZE,restore,versions,
                         original_pins,intake,store,cv2,np,m,plan,table_native,native)
from upright_survey import solve_all,versions as current,NAMES


def pins():
    return dict(context=original_pins(),solver=current(),harness=sha(Path(__file__)))


def output(root,k,label):
    require(label.isalnum(),"label")
    return root/("upright_%s_%02d.json"%(label,k))


def run(series,label,groups):
    cv2.setNumThreads(1)
    require(native.attach() and table_native.attach(),"kernels")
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
                values=solve_all(m.planes(f),m.camera(geom))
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
