"""Extra verticals must be proved by BOTH eyes and depth in this frame."""
from test_angles import angled,metadata,np,require,cv2,Counter,scene,assess
from test_roof import poses,frame,error
from test_visibility import screen
from geometry_v11 import return_gate as rg,surface_hint,island_native as im


def solve(meta,raw):
    v=rg.solve(meta,raw)
    if v.get("box"):
        require((rg.return_record(v) or rg.direct_record(v)) and
            not v["box"]["accuracy_verified"] and v["lid"]["rear_cells"]>=2 and
            v["face_support"]>=40,"invalid full solve")
    if v.get("guide"):
        g=v["guide"]
        require(surface_hint.checked(g) and g["near"] and
                not any(k in v for k in ("box","plane","surface")),"guide used as measurement")
        a,b,q,c=rg.carton_now.decoded(raw)
        for x,y,code in g["near"]:
            require(q[y,x]==code and 0<code<6144 and c[y,x]&18==2,"invented visual cue")
    return v


def alternate():
    meta=metadata()
    for opt in angled():
        obs=solve(meta,scene(meta["cam"],**opt).tobytes())
        if obs.get("box") and obs.get("rim_votes"):return obs
    raise AssertionError("missing return-face fixture")


def controls():
    meta=metadata()
    cam=meta["cam"]
    panel=scene(cam)
    raw=panel.tobytes()
    plain=solve(meta,raw)
    require(plain.get("box") and rg.direct_record(plain),"frontal fixture")
    twin=alternate()
    for name,k,z in (("wall","inliers",2),("return_face","winning",0),("return_face","corner_gap",2.1),
           ("return_face","known",0.),("return_face","solutions",False),("return_face","median_px",1.),
           ("return_face","direction",0),("rim_votes","return_vertical",12),("rim_votes","back",13),
           ("rim_votes","foot",44),("support_fit","starts",0),("support_fit","lid_tiles",True),
           ("support_fit","scale",.001),("wall","mode",0),("wall","residual",float("nan"))):
        bad=dict(twin)
        bad[name]=dict(bad[name]);bad[name][k]=z
        require(not rg.return_record(bad),"forged "+k)
    for kw in (dict(loc_ok=False),dict(loc_error=4),dict(dim=True)):
        value=solve(dict(meta,**kw),raw)
        require(not value.get("box") and not value.get("guide"),"faulty input")
    for k,z in (("left",100),("right",0),("disp_q",0),("disp_q",6144),("disp_q",65535),
                ("conf",0),("conf",18)):
        pixels=panel.copy()
        pixels[k]=z
        require(not solve(meta,pixels.tobytes()).get("box"),"missing "+k)
    for payload in (b"",raw[1:],raw+b"0"):
        for kernel in (rg.direct,rg.votes):
            try:kernel.integrated(payload,cam)
            except ValueError:pass
            else:raise AssertionError("bad buffer")
    rejected=0
    for j,opt in enumerate(angled()):
        if j%12:continue
        for change in (dict(fill="empty"),dict(fill="poster"),dict(center=opt["dist"]*.72)):
            pixels=scene(cam,**dict(opt,**change))
            require(not solve(meta,pixels.tobytes()).get("box"),"empty / poster / clipped")
            rejected+=1
    for fraction in (.05,.15,.25,.35):
        for lo,hi in ((-.25,fraction),(1.-fraction,1.25)):
            for distance in (.70,.80,.858,.883,.901,.913,.935,.949,.961):
                q=screen(meta,panel,plain,lo,hi,near=distance,shade=44)
                v=solve(meta,q.tobytes())
                require(not v.get("box"),"truncated parcel "+str((lo,hi,distance)))
                rejected+=1
    p=screen(meta,panel,plain,.3,.52,near=.75)
    g=surface_hint.guide(plain["plane"]["corners"],cam,rg.carton_now.decoded(p.tobytes()))
    require(g and g["near"] and surface_hint.checked(g),"missing cue")
    require(not surface_hint.checked(dict(g,near=[[12,24,65535]])) and
            not surface_hint.checked(dict(g,known=55)) and
            not surface_hint.checked(dict(g,near=g["near"]*2)),"invalid marks")
    print("PASS",rejected,"clipped, empty, poster, curtain negatives, metadata, buffer and evidence faults")


def ordinary():
    m=metadata()
    n,errors=Counter(),[]
    for i,o in enumerate(poses()):
        pixels=frame(i,o,m["cam"])
        v=solve(m,pixels)
        n[v["reason"]]+=1
        if i in (64,73,82):require(v["reason"]=="front_above_lid","horizontal band won")
        if v.get("box"):errors.append(error(o,m["cam"],v["box"]))
    require(len(errors)>=120 and np.max(np.asarray(errors)[:,3])<5.,"front regression")
    print("frontal and low yaw",n,"p50/p95/max LWH mm then V and center %",
           np.percentile(errors,[50,95,100],axis=0).round(3),flush=True)


if __name__=="__main__":
    cv2.setNumThreads(1)
    require(rg.direct.attach() and rg.votes.attach() and im.attach(),"kernel")
    controls()
    ordinary()
    a=assess({"entry":im.camera,"front":rg.direct.camera,"route":solve})
    require(len(a["route"])>=100 and np.max(a["route"])<2. and
            len(a["route"])>=len(a["front"]),"lost accurate rotated measurements")
