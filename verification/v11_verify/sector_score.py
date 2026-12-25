"""Geometry-only labels. Counts use ideal overlap, never reject truth with measured confidence."""
from functools import lru_cache
from sector_predict import dest,path,source,study,signature,SETS,Path,get,store,sha,require,np,argparse,WORK
from range_stream import fixture,generated,recipe as common
from adjacent_stream import recipe as front
from motion_stream import recipe as motion
from burst_stream import recipe as burst
from hazard_stream import sequence
from collections import Counter

ROWS,COLS=np.mgrid[:480,:640].astype(float)
RECIPES=dict(Range1=common,Front1=front,Move1=motion,Burst1=burst)
METHODS=study.METHODS


def score_shell(visible,z):
    # Pixel centers in the rectified binocular field. Never limit the
    # reference to where the FPGA happened to return a depth estimate.
    lvl=[]
    for i in range(5):
        sl=np.s_[:,i*128:(i+1)*128]
        depth=z[sl][visible[sl]]
        danger=np.count_nonzero(depth<=600.)
        warn=np.count_nonzero(depth<=1200.)
        lvl.append(2 if danger>=24 else 1 if warn>=24 else 0)
    return dict(severity=max(lvl),sectors=lvl)


def card_depth(rx,ry,cam,spec,eye):
    f,g,cx,cy,B=cam
    n,_,cards=spec
    z=np.full_like(rx,float(n))
    for d,u,v,width,height,_ in cards:
        X=eye*B+rx*d-(u-cx)*d/f
        Y=ry*d-(v-cy)*d/g
        mask=(abs(X)<=width*.5)&(abs(Y)<=height*.5)
        z[mask]=np.minimum(z[mask],d)
    return z


def desk_depth(rx,ry,cam,spec,eye):
    tag,params=spec
    with generated(tag,params) as key:
        C,dims,M,n,h,empty=fixture.parameters(None,key)
    table=h/np.maximum(.015,ry*n[1]+n[2])
    if empty:return table
    origin=np.array([eye*cam[-1],0.,0.])
    local=(origin-C)@M
    near=np.zeros_like(rx)
    far=table.copy()
    for j in range(3):
        ray=rx*M[0,j]+ry*M[1,j]+M[2,j]
        den=np.where(abs(ray)<1.e-12,1.e-12,ray)
        a,b=(-dims[j]/2.-local[j])/den,(dims[j]/2.-local[j])/den
        near=np.maximum(near,np.minimum(a,b))
        far=np.minimum(far,np.maximum(a,b))
    return np.where((near>0)&(near<far),near,table)


@lru_cache(maxsize=3)
def truth(cam,card,spec):
    f,g,cx,cy,B=cam
    rx=(COLS-cx)/f
    ry=(ROWS-cy)/g
    renderer=card_depth if card else desk_depth
    left=renderer(rx,ry,cam,spec,0.)
    right_x=rx-B/left
    right=renderer(right_x,ry,cam,spec,1.)
    visible=(right_x*f+cx>=0.)&(right_x*f+cx<640.)&(abs(left-right)<1.e-4)
    return score_shell(visible,left),left,visible


def compare(pred,expected):
    m=np.zeros((3,4),dtype=np.int64)
    np.add.at(m,(np.asarray(expected).ravel(),np.asarray(pred).ravel()),1)
    return dict(confusion=m.tolist(),hits=int(np.trace(m)),count=int(m.sum()),
              excess_red=int(m[:2,2].sum()),miss_red=int(m[2,:2].sum()),
              unknown=int(m[:,3].sum()),false_clear=int(m[1:,0].sum()),red_truth=int(m[2,:].sum()))


def summary(rows):
    out={}
    for k in METHODS:
        out[k]={}
        for key in ("severity","sectors"):
            out[k][key]=compare([r[k][key] for r in rows],[r["true"][key] for r in rows])
    return out


def evaluate(key,label):
    file=dest(key,label)
    groups=get(file)
    n,m=SETS[key]
    require(groups["synthetic"] and groups["code"]==signature() and len(groups["records"])==n,"changed predictor")
    data=[]
    for i,rec in enumerate(groups["records"]):
        d=path(key)/("group_%02d"%i)
        u=d/"summary.json"
        require(rec["source"]==sha(u) and len(rec["items"])==m,"source")
        frames=get(u)
        p=frames["inputs"]["camera"]
        require(p["d_cx"]==0.,"zero offset profile")
        cam=tuple(p[k] for k in ("fx","fy","cx","cy","baseline_mm"))
        specs=sequence() if key=="Hazard1" else ((t,a) for t,_,a in RECIPES[key](i))
        for j,(src,pred,spec) in enumerate(zip(frames["frames"],rec["items"],specs,strict=True)):
            require(src["hash"]==pred["hash"] and src["crc"]==pred["crc"] and src["seq"]==pred["seq"],"mismatch")
            a=source(d,src)
            expected,z,visible=truth(cam,key=="Hazard1",spec)
            err=np.abs(a["disp_q"]/64.-cam[0]*cam[-1]/z)
            e=[]
            for ok in study.masks(a["disp_q"],a["conf"]):
                valid=ok&visible
                # Counts over the same fixed full-resolution overlap region.
                bad=int(np.count_nonzero(valid&(err>1.)))
                e.append([int(valid.sum()),bad,float(err[valid].sum())])
            data.append(dict(i=i,j=j,true=expected,overlap=int(visible.sum()),quality=e,**pred["levels"]))
    report=summary(data)
    for k,r in report.items():
        print(key,k,*[(v["hits"],v["excess_red"],v["miss_red"],v["false_clear"],v["unknown"])
                                for v in r.values()])
    allpix=sum(r["overlap"] for r in data)
    quality=[]
    for valid,bad,total in np.sum([r["quality"] for r in data],axis=0):
        quality.append(dict(coverage=100*valid/allpix,bad1=100*bad/max(1.,valid),mae=total/max(1.,valid)))
    print("PIXEL",[[round(float(x),4) for x in u.values()] for u in quality])
    return dict(trials=data,summary=report,quality=quality,origin=sha(file))


def run(tag,groups):
    require(len(set(groups))==len(groups),"duplicates")
    for key in groups:
        out=evaluate(key,tag)
        print("SCORED",key,store(path(key)/("sector_score_"+tag+".json"),
               dict(out,physical=False,script=sha(Path(__file__))),True))


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("tag")
    parser.add_argument("groups",nargs="+",choices=list(SETS))
    run(**vars(parser.parse_args()))
