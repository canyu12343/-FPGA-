"""Separate numerical scoring. No partial or reordered prediction ledgers."""
from entry_score import observation,inspect,table,check_id,rangecases,burstcases
from handling_score import scenario,pose,recipe,generated,fixture
import numpy as np
from parcel_predict import (NAMES,pins,get,acquire,output,require,store,sha,Path,argparse,
                             SIZE,intake,versions,plan)


def projected_target(series,k,i,cam):
    item=observation(series,k,i,cam)
    if item is None:return None
    truth,z=item
    if series=="Handle1":
        scene=pose(scenario(k,i))
    else:
        schedule=dict(Range1=rangecases,Burst1=burstcases,Move1=recipe)[series]
        tag,_,args=list(schedule(k))[i]
        with generated(tag,args) as key:scene=fixture.parameters(None,key)
    C,size,M,_,_,empty=scene
    require(not empty and np.allclose(truth["center"],C) and np.allclose(truth["size"],size),"wrong geometry")
    directions=np.array([[x,y,r] for x in (-1.,1.) for y in (-1.,1.) for r in (-1.,1.)])
    xyz=C+(directions*size*.5)@M.T
    require(np.min(xyz[:,2])>0.,"behind lens")
    p=xyz[:,:2]/xyz[:,2:]*[cam["fx"],cam["fy"]]+[cam["cx"],cam["cy"]]
    return dict(truth,roi=np.r_[p.min(0),p.max(0)].tolist()),z


def gather(series,label):
    root,geom,proof=acquire(series)
    digest=pins()
    sealed=[]
    for k in range(SIZE[series]):
        path=output(root,k,label)
        data=get(path)
        streams=intake(root,proof,k,series)
        require(data["development"] and not data["physical"] and
                data["streams"]==versions(streams) and data["pins"]==digest,"unsealed comparison")
        order=[a for _,cases in plan(series,k) for a in cases]
        for r,(g,i) in zip(data["rows"],order,strict=True):
            require(set(r["values"])==set(NAMES) and (r["group"],r["index"])==(g,i),"crossed estimate")
            check_id(r["frame"],streams[g][0][i])
            for mode,v in r["values"].items():
                if not v.get("box"):continue
                require(v["method"]=="carton" and v["face_support"]>=40 and not v["box"]["accuracy_verified"] and v["depth_proof"]["cells"]>=4
                    and v["relief"]["cells"]>=4 and v["relief"]["wins"]>.5*v["relief"]["separated"]
                    and v["lid"]["rear_cells"]>=2 and not v["inherited_dimensions"] and
                    not v["accuracy_verified"],"invalid result")
        sealed.append((sha(path),data["rows"]))
    return root,proof,sealed


def score(series,label):
    root,proof,data=gather(series,label)
    rows=[]
    for _,group in data:
        for r in group:
            i,k=r["index"],r["group"]
            obj=projected_target(series,k,i,proof["camera"])
            item=dict(group=k,index=i,z=obj[1] if obj else 0,positive=bool(obj))
            for name,v in r["values"].items():
                item[name]=inspect(v,*obj) if obj else dict(returned=bool(v.get("box")),
                                    reason=v.get("reason"),ms=v.get("ms"))
                item[name].update(face=bool(v.get("plane")),roi=v.get("surface",{}).get("roi"))
            rows.append(item)
    report=table(rows,series)
    path=root/("parcel_score_"+label+".json")
    checksum=store(path,dict(physical=False,development=True,inputs=[x for x,g in data],
           rows=rows,report=report,code=[sha(Path(__file__)),sha(Path(__file__).with_name("entry_score.py"))]),True)
    print("SCORED",checksum)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("series",choices=SIZE)
    p.add_argument("label")
    score(**vars(p.parse_args()))
