"""Developer train samples only. Isolate errors by stage. Labels enter printout only."""
from dev_cache import get,CACHE,np,json,ctl,GROUPS
import observed_cuboid_v9 as v
import argparse
import cv2


def record(group,index):
    rec=json.loads((CACHE/group/"cases.json").read_text())["rows"][index]
    l,r,q,k=get(group,rec)
    meta=rec["info"]
    cam=tuple(k.get(a,0.) for a in ("fx","fy","cx","cy","baseline_mm","d_cx"))
    d,valid,_,wt=v.canonicalize_pair(q,6,cam[5],k["conf_u8"],True)
    if k["conf_u8"] is not None:valid&=(k["conf_u8"]&16)==0
    fb=cam[0]*cam[4]
    valid &=(d>fb/12000)&(d<fb/120)
    rays=v.camera_rays(q.shape,*cam[:4])
    plane=v.support(rays,d,valid,wt,fb,None)
    n,b=plane["n"],plane["d"]
    ex=np.cross(n,[1.,0.,0.]);ex/=np.linalg.norm(ex)
    basis=np.column_stack((ex,np.cross(n,ex)))
    mask,hmap,sd=v.component(plane,d,valid,(l,r,cam[5]))
    rr=rays[mask].astype(float)
    obs=d[mask]
    xy=(rr@basis)*(fb/obs[:,None])
    seed=v.initialize(xy,hmap[mask],sd*b/np.median(obs))
    def outline(q):
        lines=[]
        for e,im in enumerate((l,r)):
            uv=v.project(q,n,b,basis,cam,e)
            lines.append([len(list(v.observed_edges(im.astype("f"),uv,band))) for band in (7,3,1.5,1)])
        return np.sum(lines,axis=0).tolist()
    p=round(float(np.rad2deg(np.arcsin(-n[2]))),2)
    print(index,"pitch",p,"sd",round(sd,4),"fg",int(mask.sum()),"top",np.round(np.percentile(hmap[mask],[80,95,99]),1),
          "seed",np.round(seed,1),"LWH",np.round(meta["truth"],1),"lines",outline(seed))
    return locals()

if __name__=="__main__":
    ap=argparse.ArgumentParser()
    ap.add_argument("group",choices=GROUPS)
    ap.add_argument("indices",nargs="+",type=int)
    i=ap.parse_args()
    for index in i.indices:
        try:record(i.group,index)
        except ValueError as exc:print(index,str(exc))

