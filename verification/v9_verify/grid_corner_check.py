"""Historical B3 internal consistency only. Methods fixed before looking at any raw pair."""
import metric_scale as base
from metric_scale import (np,cv2,sha,read,OUT,ROOT,B3,Path,datetime,rel,need,CRIT,json,argparse)
from rect_grid_v9 import OPTIONS,make_grid,image
from grid_precision import inputs
HERE=Path(__file__).resolve()
CONTROL=ROOT/"verification/board_test_kit/results_v9/metric_scale_20261220_202422_750484.json"
PLAN=ROOT/"verification/board_test_kit/results_v9/optical_grid_20261220_212422_650507.json"
SCHEME_HASH="a09a642ba91a842efe11900aa8eb86a7622d4f4905bf89538247690c5ee86c40"


def dependencies():
    arm=read(PLAN)
    need(sha(PLAN)==SCHEME_HASH and arm["sources"]==inputs() and
         arm["calibration_only"]==["B3"] and arm["images_read"]==0,"method was not frozen")
    return {**inputs(),**{rel(p):sha(p) for p in [CONTROL,PLAN,HERE]}}


def compare(folder,held,cal,shape,control):
    out={k:[] for k in ("ray","float",*OPTIONS)}
    seen=np.ones(54,dtype=bool)
    orig=seen.copy()
    for e in (1,2):
        K,D,R,P=[np.asarray(cal[k+str(e)],float) for k in "KDRP"]
        raw=base.load(folder/held[0].replace("_L.png","_"+("L" if e==1 else "R")+".png"))
        ideal=cv2.undistortPoints(held[1+e],K,D,R=R,P=P)
        x,y=np.rint(ideal[:,0]).astype(int).T
        covered=(x>=0)&(x<shape[0])&(y>=0)&(y<shape[1])
        out["ray"].append(ideal[:,0].astype(float))
        old,legal=base.images(raw,cal,e,shape)
        views={"float":old["float"]}
        covered[covered]&=legal[y[covered],x[covered]].astype(bool)
        orig&=covered
        map_x,map_y=cv2.initUndistortRectifyMap(K,D,R,P,shape,cv2.CV_32FC1)
        joint=legal.copy()
        for name,mode in OPTIONS.items():
            grid=make_grid(map_x,map_y,mode)
            new,ok=image(raw,grid,mode)
            if name=="stock":need(np.array_equal(old["grid"],new),"old sampler changed")
            views[name]=new
            joint&=cv2.erode(ok.astype("u1"),np.ones((15,15),"u1"),borderValue=0)
        covered[covered]&=joint[y[covered],x[covered]].astype(bool)
        seen&=covered
        for key,pic in views.items():
            guess=ideal.copy()
            guess[~covered]=np.nan
            if covered.any():guess[covered]=cv2.cornerSubPix(pic,ideal[covered].copy(),(5,5),(-1,-1),CRIT)
            out[key].append(guess[:,0].astype(float))
    p,q=cal["P1"],cal["P2"]
    B=float(-q[0,3]/q[0,0])
    need(held[0]==control["pair"] and abs(B-control["baseline_mm"])<1.e-6 and
         (~orig).sum()==control["outside"],"different source or optical model")
    result=dict(pair=held[0],baseline_mm=B,usable=int(seen.sum()),extra_excluded=int((orig&~seen).sum()),arms={})
    for name,eyes in out.items():
        r=base.rectified(eyes,cal,seen)
        if result["extra_excluded"]==0 and name in ("ray","float","stock"):
            known=control["measures"]["grid" if name=="stock" else name]
            need(all(np.allclose(r[k],known[k],rtol=0.,atol=1.e-6) for k in ("raw_mm","plane_mm","p95_dy_px")),
                 "not the reference calculation")
        if name not in ("ray","float"):
            delta=[t[seen]-u[seen] for t,u in zip(eyes,out["float"])]
            r["float_match_px"]=np.percentile(abs(delta[0]-delta[1]),95,axis=0).tolist()
        result["arms"][name]=r
    return result


def metrics(rows,spans):
    def trio(x):return np.percentile(x,[50,95,100],axis=0).tolist()
    result={}
    for name in rows[0]["arms"]:
        v=[r["arms"][name] for r in rows]
        plane=np.asarray([t["plane_mm"] for t in v])
        xyz=np.asarray([t["raw_mm"] for t in v])
        worst=lambda m:np.max(100.*abs(m/spans-1),axis=1)
        out=dict(plane_worst_pct=trio(worst(plane)),direct_worst_pct=trio(worst(xyz)),
                 p95_vertical_px=trio([t["p95_dy_px"] for t in v]))
        if "float_match_px" in v[0]:
            out["per_pair_p95_offset_from_float_px"]=trio([t["float_match_px"] for t in v])
        result[name]=out
    return result


def run():
    before=dependencies()
    f,cal,cam,names,sign=base.identify(B3)
    prior=read(CONTROL)
    need(sign==prior["files"] and prior["usable_pairs"]==15,"changed original inputs")
    pitch=float(cal["square_mm"])
    shape=(cam["width"],cam["height"])
    board=np.zeros((54,3),"f")
    board[:,:2]=np.mgrid[0:9,0:6].T.reshape(-1,2)*pitch
    pairs,rejected=base.select(f,names,shape,board)
    need(len(pairs)==15 and shape==(160,120),"lost pairs")
    rows=[]
    for i,held in enumerate(pairs):
        other,_=base.fit(pairs[:i]+pairs[i+1:],shape)
        row=compare(f.parent,held,other,shape,prior["rows"]["leave_one_out"][i])
        rows.append(row)
        print(i+1,row["pair"],row["usable"],flush=True)
    spans=[8*pitch,5*pitch]
    result=metrics(rows,spans)
    need(base.identify(f)[-1]==sign and before==dependencies(),"input changed")
    return dict(source=rel(B3),sources=before,images=sign,shape=shape,spans_mm=spans,scope="internal LOO",
                raw_pairs=len(names),kept=len(pairs),common=sum(x["usable"] for x in rows),
                grid_plan=SCHEME_HASH,external=False,blind=False,hardware_stereo=False,rows=rows,summary=result)


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    cli.add_argument("--check",type=Path)
    o=cli.parse_args()
    cv2.setNumThreads(1)
    d=run()
    if o.check:
        path=o.check
        need(read(path)==json.loads(json.dumps(d)),"different remeasurement")
    else:
        path=OUT/("grid_loo_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f")+".json")
        with path.open("x") as f:json.dump(d,f,indent=2,allow_nan=False)
    for k,v in d["summary"].items():
        print(k,np.round(v["plane_worst_pct"],4),np.round(v["p95_vertical_px"],4))
    print("PASS",path,sha(path))

