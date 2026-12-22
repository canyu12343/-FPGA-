"""Adversarial nearer structures. Analytic cameras and renderer only."""
from test_island import np,cv2,require,metadata,scene,cn,im
from geometry_v11 import visibility



def screen(meta,raw,original,start,stop,*,near=.71,shade=72,material=True,stereo=True):
    """Place a separate opaque screen in front of part of the imaged parcel."""
    cam=meta["cam"]
    b=original["box"]
    pt=np.asarray(b["corners"])
    front=pt[:4]
    # The screen lies on one camera-parallel plane. Each eye independently
    # observes its edges. Invalid disparity is never used to simulate support.
    uv=np.asarray(b["left"])
    u=uv[:,0].min();span=np.ptp(uv[:,0])
    l,r=u+span*start,u+span*stop
    t=uv[:,1].min();h=np.ptp(uv[:,1])
    z=near*front[:,2].min()
    disparity=cam["fx"]*cam["baseline_mm"]/z+cam["d_cx"]
    out=raw.copy()
    for j,eye in enumerate(("left","right")):
        if material:
            cover=np.zeros(out.shape,"u1")
            lo=int(round(l-j*disparity));hi=int(round(r-j*disparity))
            cv2.rectangle(cover,(lo,int(t-.15*h)),(hi,int(t+1.15*h)),255,-1)
            alpha=cv2.GaussianBlur(cover,(5,5),.85)/255.
            out[eye]=np.rint(out[eye]*(1.-alpha)+shade*alpha).astype("u1")
            out["raw_"+eye]=out[eye]
    mask=np.zeros(out.shape,"u1")
    cv2.rectangle(mask,(int(round(l)),int(t-.15*h)),(int(round(r)),int(t+1.15*h)),1,-1)
    out["disp_q"][mask>0]=int(round(64*disparity))
    out["conf"][mask>0]=130 if stereo else 0
    return out


def exercise():
    cv2.setNumThreads(1)
    require(im.attach() and cn.attach(),"build required")
    meta=metadata()
    cam=meta["cam"]
    clean=scene(cam)
    obj=cn.camera(meta,clean.tobytes(),roof=True)
    good=im.camera(meta,clean.tobytes())
    require(good["box"]==obj["box"] and not visibility.blocked(good["visibility"]),"clean control")
    old_bad=[]
    rejects=total=0
    for amount in (.05,.15,.25,.35):
        for side in (0,1):
            l,r=(1-amount,1.25) if side else (-.25,amount)
            for near in (.7,.8,.858,.883,.901,.913,.935,.949,.961):
                raw=screen(meta,clean,obj,l,r,shade=44,near=near)
                blob=raw.tobytes()
                old=cn.camera(meta,blob,roof=True)
                new=im.camera(meta,blob)
                require("box" not in new,"truncated span")
                total+=1
                if old.get("box"):
                    require(new["reason"]=="occluded_carton" and
                            visibility.valid(new["visibility"]) and visibility.blocked(new["visibility"]),
                            "missing visibility proof")
                    rerun=im.solve(meta,blob)
                    require(rerun==new,"fallback overrode a foreground veto")
                    old_bad.append(old["box"]["dims"][0])
                    rejects+=1
    require(rejects>=20 and min(old_bad)<110.,"control lost sensitivity")
    print("native screening",total,"unvetted",len(old_bad),"shortest mm",round(min(old_bad),3),
          "blocked",rejects)
    controls=0
    for start,end in ((-.22,-.055),(1.055,1.22)):
        for near in (.75,.86,.91,.97):
            # Nearby structure with a real air gap.
            raw=screen(meta,clean,obj,start,end,near=near)
            proof=visibility.observe(obj["box"],raw["disp_q"],raw["conf"],cam)
            require(visibility.valid(proof) and not visibility.blocked(proof),"separate clutter")
            controls+=1
    raw=screen(meta,clean,obj,.39,.62,near=.68)
    q=raw["disp_q"]
    for conf in (raw["conf"],np.zeros_like(q,"u1"),np.full_like(q,18,"u1")):
        proof=visibility.observe(obj["box"],q,conf,cam)
        require(visibility.blocked(proof)==bool((conf==130).any()),
                "Q6 confidence ignored")
    require(not visibility.valid(dict(proof,outside_r=26)) and
            not visibility.valid(dict(proof,interior=-1)) and not visibility.valid(None),"forged proof")
    raw=clean.copy()
    raw["disp_q"][::11,::17]=5800
    require(not visibility.blocked(visibility.observe(obj["box"],raw["disp_q"],raw["conf"],cam)),
            "isolated speckle")
    print("PASS",controls,"separated props, interior curtain, confidence veto and isolated faults")


if __name__=="__main__":exercise()
