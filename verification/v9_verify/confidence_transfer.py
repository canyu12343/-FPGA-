"""TRAIN-only analysis of observed SGM/ZNCC11 confidence. No geometry solver.
Use ray labels *only for scoring* previously generated matcher outputs.
"""
from paired_v9 import observations,OUT,ROOT,Path,json,save,sha,np
from placement_matrix import poses,box,trace
import cv2,psutil,time,shutil,argparse

def score(shot,ideal,view):
    l,r,q,c=shot
    fx,fy,cx,cy=(c[k] for k in ("fx","fy","cx","cy"))
    B=c["baseline_mm"]
    axes,origin,half,b=shape=box(view)
    xyz=(np.indices((2,2,2)).reshape(3,-1).T*2.-1.)*half@axes+origin
    corners=xyz[:,:2]/xyz[:,2:]*[fx,fy]+[cx,cy]
    x0,y0=np.maximum(0,np.floor(corners.min(axis=0)-12).astype(int))
    x1,y1=np.minimum(l.shape[::-1],np.ceil(corners.max(axis=0)+13).astype(int))
    crop=np.s_[y0:y1,x0:x1]
    y,x=np.indices((y1-y0,x1-x0),dtype="f")
    vis,z,face,_=trace((x+x0-cx)/fx,(y+y0-cy)/fy,0.,shape)
    exact=fx*B/np.maximum(1.,z)+c["d_cx"]
    if not np.allclose(ideal[crop][vis]/64,exact[vis],atol=.00782,rtol=0):
        raise ValueError("view mismatch")
    dist=cv2.distanceTransform(vis.astype("uint8"),cv2.DIST_L2,5)
    inside=vis&(dist>5.5)
    roof=inside&(face==2)
    sides=inside&~roof
    rim=vis&~inside
    conf=c["conf_u8"][crop]
    d=q[crop]
    e=d/64.-exact
    valid=(d>0)&(d<65535)
    raw=valid&((conf&0x12)==0x02)
    refined=raw&((conf&128)!=0)
    reliable=refined&((conf&0x6f)==0x6f)
    out=[]
    for area,region in [("box",vis),("rim",rim),("inside",inside),("roof",roof),("side",sides)]:
        for name,m in [("valid",valid),("raw",raw),("refined",refined),("full",reliable)]:
            hit=m&region
            row=dict(region=area,subset=name,pixels=int(region.sum()),used=int(hit.sum()))
            if hit.any():
                err=e[hit]
                row.update(mae=float(np.mean(abs(err))),bias=float(np.median(err)),
                          q50=float(np.median(abs(err))),q90=float(np.percentile(abs(err),90)),
                          within_010=int(np.sum(abs(err)<.10)),within_025=int(np.sum(abs(err)<.25)),
                          over_1=int(np.sum(abs(err)>=1.)))
            out.append(row)
    return out


def run(name):
    assert name.isalnum()
    dest=OUT/f"confidence_{name}"
    dest.mkdir()
    psutil.Process().nice(psutil.BELOW_NORMAL_PRIORITY_CLASS)
    files=[Path(__file__).with_name(x) for x in ("paired_v9.py","placement_matrix.py","confidence_transfer.py")]
    files.append(ROOT/"verification/sim_python/stereo_v6_golden.py")
    src={p.relative_to(ROOT).as_posix():sha(p) for p in files}
    save(dest/"sources.json",src)
    for p in files:shutil.copyfile(p,dest/p.name)
    result=[]
    with (dest/"scenes.jsonl").open("x") as f:
        for g in ["carton","white"]:
            for obs,(shot,ideal,meta) in zip(poses(),observations(g)):
                while psutil.virtual_memory().available<1250*1024**2:time.sleep(4)
                assert obs["seed"]==meta["seed"] and obs["sample"]==meta["scene"]
                vals=score(shot,ideal,obs)
                for x in vals:
                    row=dict(appearance=g,index=meta["index"],source=meta["source"],z=meta["z"],**x)
                    print(json.dumps(row,allow_nan=False),file=f)
                    result.append(row)
                f.flush()
            for area in ("box","rim","inside","roof","side"):
                for group in ("raw","refined","full"):
                    s=[x for x in result if x["region"]==area and x["subset"]==group and x["appearance"]==g and x["pixels"]>0]
                    print(g,area,group,len(s),np.round([np.median([v["used"]/v["pixels"] for v in s]),
                        np.median([v.get("within_010",0)/v["pixels"] for v in s]),
                        np.median([v["q50"] for v in s if v["used"]>=10])],4),flush=True)
    assert len(result)==3200 and all(sha(ROOT/k)==v for k,v in src.items())
    save(dest/"complete.json",dict(n=len(result),records=sha(dest/"scenes.jsonl"),sources=sha(dest/"sources.json")))

if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("name")
    run(p.parse_args().name)
