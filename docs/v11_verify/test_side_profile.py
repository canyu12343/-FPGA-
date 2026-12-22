"""Free-plane and side-wall checks on geometric development fixtures. No camera."""
from collections import Counter
from test_parcel_kernel import np,cv2,native,carton_now,scene,metadata,require
from geometry_v11 import side_profile as sp,measure as m,crease_native as cpu
from face_crosscheck import compare


def acceptable(readings):
    return all(r["worst"]<.09 and r["margin"]>.003 and abs(r["shift"])<=2.75 for r in readings)


def solutions(meta,raw):
    # All inputs are just pixels and camera parameters. Do not pass the
    # geometry used by the simulator into any model.
    v=native.analyze(meta,raw,5)
    alt=cpu.camera(meta,raw)
    require(alt.get("reason")==v["reason"] and bool(alt.get("box"))==bool(v.get("box")),
            "wrong cold-start result")
    if not v.get("box"):return dict(reason=v["reason"])
    data=carton_now.decoded(raw)
    b=v["box"]
    pts=np.asarray(b["corners"])
    x=dict(original=float(np.linalg.norm(pts[2]-pts[0])))
    if "edges" in alt:
        x["native"]=alt["plane"]["observed"][0]
        require(alt["depth_proof"]["cells"]>=4 and alt["relief"]["cells"]>=4 and
                alt["lid"]["rear_cells"]>=2 and not alt["box"]["accuracy_verified"],"new proof")
    else:require(alt["box"]==b,"did not preserve original measurement")
    for method in ("step","free","shared"):
        try:
            updated,sizes,obs=sp.evaluate(b,data,meta["cam"],method)
            if not acceptable(obs):continue
            # A shift along the front does not change the two remaining axes.
            require(np.allclose(updated[[1,4]]-updated[0],pts[[1,4]]-pts[0],atol=1.e-8),
                    "unsupported extents changed")
            x[method]=float(sizes[0])
        except m.NUMERIC:continue
    try:
        updated,sizes,obs=sp.review(b,data,meta["cam"])
        x["wide"]=float(sizes[0])
    except m.NUMERIC:pass
    if "native" in x:
        require("wide" in x and abs(x["wide"]-x["native"])<.01,"solver disagreement")
    try:
        v=compare(v["plane"],data,meta["cam"])
        x["isolated"]=.5*(v["left_mm"][0]+v["right_mm"][0])
    except m.NUMERIC:pass
    return x


def study():
    cv2.setNumThreads(1)
    require(native.attach() and cpu.attach(),"build parcel kernels")
    rows=[]
    meta=metadata()
    for j,(d,dims) in enumerate(((529.,(157.,83.,114.)),(715.,(181.,45.,91.)),
                                  (1000.,(161.,114.,99.)),(1250.,(221.,132.,102.)))):
        for pitch in (21.,31.):
            for yaw in (-18.,-12.,-6.,0.,6.,12.,18.):
                for k,options in enumerate(({},dict(level=(37,210,146,88),printing=True),
                        dict(level=(76,165,138,118),flank=2.))):
                    opts=dict(dist=d,dims=dims,yaw=yaw,pitch=pitch,center=(-1)**k*(10.+j*.75),
                           desk=d*np.tan(np.radians(pitch))+.45*dims[2],**options)
                    buf=scene(meta["cam"],**opts)
                    if k==1:
                        gen=np.random.default_rng(500+len(rows))
                        for eye in ("left","right"):
                            buf[eye]=np.clip(np.rint(buf[eye]+gen.normal(0.,1.8,buf.shape)),0,255).astype("u1")
                    x=solutions(meta,buf.tobytes())
                    rows.append((k,dims[0],x))
    failures=Counter(row.get("reason") for k,L,row in rows if "original" not in row)
    print("inputs",len(rows),"base refusals",dict(failures))
    for phase in (0,1,2,None):
        cases=[(L,v) for k,L,v in rows if "original" in v and (phase is None or k==phase)]
        for name in ("original","step","free","shared","isolated","wide","native"):
            valid=[(L,v) for L,v in cases if name in v]
            if not valid:continue
            before=np.array([abs(v["original"]-L) for L,v in valid])
            after=np.array([abs(v[name]-L) for L,v in valid])
            all_errors=np.array([abs(v.get(name,v["original"])-L) for L,v in cases])
            print(phase,name,"n",len(valid),"mean",round(before.mean(),4),round(after.mean(),4),
                "combined",np.round([np.mean(all_errors),*np.percentile(all_errors,[50,95,100])],4),
                "worse>1mm",int((after-before>1.).sum()))
    estimates=[(L,v) for _,L,v in rows if "original" in v]
    need_check=[abs(v.get("native",v["original"])-L) for L,v in estimates]
    require(len(estimates)>=115 and len(need_check)==len(estimates) and
            sum("native" in v for _,v in estimates)>=100 and
            np.mean(need_check)<.2 and np.max(need_check)<2.,"profile regression")
    # Current physical angles and materials are intentionally not inputs.
    for fill in ("empty","poster"):
        for angle in (-10.,0.,10.):
            buf=scene(meta["cam"],fill=fill,yaw=angle).tobytes()
            require(set(solutions(meta,buf))=={"reason"},"invented side")
    print("PASS no new positive from flat controls")


if __name__=="__main__":study()
