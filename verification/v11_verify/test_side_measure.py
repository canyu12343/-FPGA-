"""Independent side evidence. Analytical solids only, no saved images."""
from test_angles import metadata,angled,error,scene,np,cv2,require,Counter
from test_roof import poses,frame,error as front_error
from test_visibility import screen
from geometry_v11 import side_measure as sm


def build():
    cv2.setNumThreads(1)
    require(sm.wn.attach() and sm.sv.attach() and sm.kernel.attach(),"missing solver")


def check(v):
    if v.get("box"):
        require(v["reason"]=="verified_carton" and v.get("plane") and not v["box"]["accuracy_verified"]
            and (sm.complete_record(v) or (sm.exterior_ok(v.get("exterior")) and
                  (sm.rg.direct_record(v) or sm.rg.return_record(v)))),"unproven complete")
    if v.get("side_witness"):
        side=v["side_witness"]
        require(v.get("plane") and v["surface"]["found"] and not v.get("box") and
                v["proposal"]=="measured_side" and v["reason"]=="visible_side" and sm.face_record(side) and
                side["points"]==v["face_support"] and
                np.allclose([side["span"],side["height"]],v["plane"]["observed"],atol=1.e-4,rtol=0.),
                "wrong partial observation")
    return v


def challenge():
    meta=metadata()
    cam=meta["cam"]
    by=Counter()
    measured=[]
    for j,opt in enumerate(angled()):
        if j%6:continue
        base=scene(cam,**opt)
        v=check(sm.camera(meta,base.tobytes()))
        if not v.get("box"):continue
        for sign in (-1,1):
            a,b=(-.3,.21) if sign<0 else (.79,1.3)
            for r in (.77,.93):
                pix=screen(meta,base,v,a,b,near=r,shade=29)
                result=check(sm.solve(meta,pix.tobytes()))
                by[result["reason"]]+=1
                if result.get("box"):
                    print("occluded output",j,sign,r,error(opt,cam,result["box"]).round(2),flush=True)
                if result.get("side_witness"):
                    u,h=result["plane"]["observed"]
                    l,w,t=opt["dims"]
                    measured.append([min(abs(u-l)/l,abs(u-w)/w),abs(h-t)/t])
    print("curtains",sum(by.values()),by,"partial errors in %",
        np.round(100.*np.percentile(measured,[50,95,100],axis=0),3) if measured else "-",flush=True)
    require(by["verified_carton"]==0,"hidden surface produced a volume")
    require(len(measured)>=4 and np.max(measured)<.08,"missing or clipped return")


def accuracy():
    m=metadata();cam=m["cam"]
    for kind in ("angled","small"):
        tally=Counter()
        values=[]
        for j,o in enumerate(angled() if kind=="angled" else poses()):
            raw=scene(cam,**o).tobytes() if kind=="angled" else frame(j,o,cam)
            v=check(sm.solve(m,raw))
            tally[v["proposal"] if v.get("box") else v["reason"]]+=1
            if not v.get("box"):continue
            e=error(o,cam,v["box"]) if kind=="angled" else front_error(o,cam,v["box"])
            if kind=="small":e[:3]*=100./np.asarray(o["dims"])
            if max(e)>3.:print("inspect",kind,j,v["proposal"],e.round(2),flush=True)
            values.append(e)
        print(kind,tally,len(values),"joint2",int((np.max(values,axis=1)<2).sum()),
                "pct",np.round(np.percentile(values,[50,95,100],axis=0),3),flush=True)
        if kind=="angled":require(len(values)>=110 and np.max(values)<2.,"angled accuracy")
        else:require(len(values)>=120 and np.max(values)<5.,"small accuracy")


if __name__=="__main__":
    build()
    accuracy()
    challenge()
