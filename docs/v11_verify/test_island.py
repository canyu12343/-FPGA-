"""Independent geometric controls for the disparity proposal. No station IO."""
from test_roof import poses,metadata,scene,frame,error,cv2,np,Counter,require,cn
from geometry_v11 import island_native as im


def bridge(cam,options,kind):
    """Only the renderer changes radiance. Preserve the native disparity in both cases."""
    box=scene(cam,**options)
    for eye in ("left","right"):
        a=box[eye]
        level=options.get("level",(50,215))[1]
        y,x=np.where(a>=level-3)
        if not x.size:continue
        if kind=="bar":
            h=int(np.median(y))
            u=np.nonzero(a[h]>145)[0]
            if u.size:a[h-7:h+8,:u[0]+5]=level
        elif kind=="grad":
            w=np.clip((np.arange(640)-80)/470.,0.,1.)
            a[:]=np.rint(a*.38+151*w+10).astype("u1")
        elif kind=="bands":
            h=int(np.median(y))
            a[h-6:h+7,:]=226
        else:raise ValueError("optical fixture")
        box["raw_"+eye]=a
    return box


def controls(meta):
    cam=meta["cam"]
    x=bridge(cam,next(poses()),"bar")
    raw=x.tobytes()
    a=im.camera(meta,raw)
    require(im.valid_record(a) and not cn.camera(meta,raw,roof=True).get("box"),"missing independent support")
    for key,bad in (("area",1),("cells",-90),("interior",1),("right",0),("overlap",1.1),
              ("coverage",0.),("support",True),("tiles",4),("rear",0),("error_px",np.nan),
              ("farther",.5),("accepted",0),("spread",-1.),("columns",5),("front_top",0.),("candidates",0),("failure",16)):
        evidence=dict(a["island"],**{key:bad})
        require(not im.valid_proposal(evidence) and not im.valid_record(dict(a,island=evidence)),
                "invalid evidence "+key)
    require(not im.valid_record(dict(a,face_support=a["face_support"]+1)) and
        not im.valid_record(dict(a,lid=dict(a["lid"],cells=0))),"borrowed support")
    for f in (dict(loc_error=8),dict(dim=True),dict(loc_ok=False)):
        require(not im.solve(dict(meta,**f),raw).get("box"),"bypassed input gate")
    for key,value in (("right",0),("left",120),("conf",0),("conf",18),("disp_q",0),
                      ("disp_q",65535),("disp_q",6144)):
        v=x.copy()
        v[key]=value
        require(not im.camera(meta,v.tobytes()).get("box"),"missing evidence "+key)
    n=0
    for j,o in enumerate(poses()):
        if j%12:continue
        for options in (dict(fill="empty"),dict(fill="poster"),dict(center=o["dist"]*.66)):
            z=bridge(cam,dict(o,**options),"bands")
            require(not im.camera(meta,z.tobytes()).get("box"),"accepted empty, print or clipped object")
            n+=1
    for payload in (b"",raw[1:],raw+b"\0"):
        try:im.integrated(payload,cam)
        except ValueError:continue
        raise AssertionError("bad length")
    print("PASS",n,"empty, paper and clipped controls + missing optics/Q6, flags and receipt tamper")


def compare(meta):
    cam=meta["cam"]
    summary={}
    errors=[]
    contributions=[]
    for j,o in enumerate(poses()):
        modes=("ordinary",) if j%3 else ("ordinary","bar","bands","grad")
        for kind in modes:
            raw=frame(j,o,cam) if kind=="ordinary" else bridge(cam,o,kind).tobytes()
            old=cn.camera(meta,raw,roof=True)
            new=im.camera(meta,raw)
            alt="island" in new
            if old.get("box") or old.get("plane") or not alt:
                require(old=={k:v for k,v in new.items() if k!="visibility"},"changed other evidence")
            else:
                require(im.valid_record(new) and new.get("box") and
                  not new["box"]["accuracy_verified"],"unwitnessed new box")
                contributions.append(error(o,cam,new["box"]))
            ss=summary.setdefault(kind,Counter())
            ss["n"]+=1
            ss["old"]+=int("box" in old)
            ss["new"]+=int("box" in new)
            ss["extra"]+=int(alt)
            if new.get("box"):errors.append(error(o,cam,new["box"]))
    print("Native comparison",summary)
    for name,rows in (("additions",contributions),("all",errors)):
        v=np.asarray(rows)
        print(name,len(v),"L W H mm then V and center %",np.percentile(v,[50,95,100],axis=0).round(4))
    require(len(contributions)>=75 and max(x[1] for x in contributions)<6 and
            np.percentile(np.asarray(contributions)[:,3],95)<3.5,"unsafe or missing additions")


if __name__=="__main__":
    cv2.setNumThreads(1)
    require(im.attach() and cn.attach(),"build optics first")
    controls(metadata())
    compare(metadata())
