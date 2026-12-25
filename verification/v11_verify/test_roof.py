"""Independent pinhole, occlusion, structured-disparity and print controls.
Uses analytical raster data only. No station, camera, labels or stored frames.
"""
from collections import Counter
from test_parcel_kernel import metadata,require,scene,np,cv2
from geometry_v11 import crease_native as cn,roof_contract as proof


def poses():
    for j,(d,dims) in enumerate(((529.,(157.,83.,114.)),(715.,(181.,45.,91.)),
                                 (1000.,(161.,114.,99.)),(1250.,(221.,132.,102.)))):
        for pitch in (21.,31.):
            for yaw in (-18.,-12.,-6.,0.,6.,12.,18.):
                for k,options in enumerate(({},dict(level=(37,210,146,88),printing=True),
                       dict(level=(76,165,138,118),flank=2.))):
                    yield dict(dist=d,dims=dims,yaw=yaw,pitch=pitch,center=(-1)**k*(10.+j*.75),
                         desk=d*np.tan(np.radians(pitch))+.45*dims[2],**options)


def frame(n,options,cam):
    pixels=scene(cam,**options)
    if n%3==1:
        gen=np.random.default_rng(500+n)
        for eye in ("left","right"):
            pixels[eye]=np.clip(np.rint(pixels[eye]+gen.normal(0.,1.8,pixels.shape)),0,255).astype("u1")
    return pixels.tobytes()


def measure(meta,raw):
    old=cn.camera(meta,raw)
    new=cn.camera(meta,raw,roof=True)
    if new.get("box"):
        require(proof.valid_record(new) and new["depth_proof"]["cells"]>=4 and
                not new["box"]["accuracy_verified"] and new["lid"]["rear_cells"]>=2 and
                new["relief"]["cells"]>=4,"missing 3-D witness")
        require(old.get("box") or (old["reason"]=="ambiguous_rear" and
             new["roof_mode"]=="recovered"),"unexpected change of acceptance")
    return old,new


def known_center(o):
    t=np.radians(o["pitch"])
    p=np.radians(o["yaw"])
    up=np.array([0.,-np.cos(t),-np.sin(t)])
    right=np.array([1.,0.,0.])
    away=np.cross(up,right)
    depth=away*np.cos(p)-right*np.sin(p)
    return (o["dist"]*away+o["center"]*right-o["desk"]*up+
            .5*o["dims"][2]*up+.5*o["dims"][1]*depth)


def error(o,cam,box):
    size=np.asarray(o["dims"])
    ds=np.asarray(box["dims"])
    center=known_center(o)
    truth=np.linalg.norm(center-[cam["baseline_mm"]*.5,0.,0.])
    return np.abs(np.r_[ds-size,100.*(box["volume_cm3"]*1000/size.prod()-1.),
                         100.*(box["rig_range_mm"]/truth-1.)])


def validate(meta):
    rows=[]
    failures=Counter()
    changes=Counter()
    for n,o in enumerate(poses()):
        buf=frame(n,o,meta["cam"])
        old,new=measure(meta,buf)
        if not old.get("box"):failures[old["reason"]]+=1
        if not old.get("box") or not new.get("box"):
            changes["added"]+=int(bool(new.get("box")))
            changes["lost"]+=int(bool(old.get("box")))
            continue
        changes["adjusted"]+=int("crossing" in new)
        changes["replaced_print"]+=int("stripe" in new)
        rows.append([error(o,meta["cam"],v["box"]) for v in [old,new]])
        if n==43:
            require("stripe" in new and rows[-1][0][1]>15. and rows[-1][1][1]<.5,
                    "printed band won over the true edge")
            require(not proof.valid_record(dict(new,stripe=dict(new["stripe"],new_ends=0))),
                    "forged transition")
    r=np.array(rows)
    print("168",len(rows),"common",dict(failures),dict(changes))
    print("metrics: absolute L W H in mm, V and rig distance in %")
    for j in range(2):
        print("direct" if j==0 else "integrated","mean",r[:,j].mean(0).round(4),
              "p50/95/max",np.percentile(r[:,j],[50,95,100],axis=0).round(4))
    require(len(r)>=115 and not changes["lost"] and
            r[:,1,1].mean()<r[:,0,1].mean() and r[:,1,2].mean()<r[:,0,2].mean()
            and np.mean(r[:,1,3])<np.mean(r[:,0,3]) and r[:,1,1].max()<6.,
            "precision regression")
    print("PASS paired analytical geometry")


def biased(cam,d,dims,yaw,amount):
    # Simulate a weak line straddling a fold plus opposite disparity errors
    # on the near and far portions of the lid. Only the renderer knows size.
    pitch,roll=17.,5.
    desk=d*np.tan(np.radians(pitch))+.45*dims[2]
    def drawing(band):
        return scene(cam,dist=d,dims=dims,pitch=pitch,yaw=yaw,flank=band,
                     desk=desk,roll=roll,level=(46,213,211,176))
    tinted=drawing(2.7)
    plain=drawing(0.)
    for k in ("left","right"):
        tinted[k]=np.rint(.84*plain[k]+.16*tinted[k]).astype("u1")
    y,x=np.mgrid[:480,:640]
    rays=np.stack([(x-cam["cx"])/cam["fx"],(y-cam["cy"])/cam["fy"],np.ones_like(x)],-1)
    t,p,b=np.radians([pitch,yaw,roll])
    up=np.array([np.sin(b)*np.cos(t),-np.cos(b)*np.cos(t),-np.sin(t)])
    across=np.array([np.cos(b),np.sin(b),0.])
    forward=-across*np.sin(p)+np.cross(up,across)*np.cos(p)
    q=tinted["disp_q"].astype("d")
    z=cam["fx"]*cam["baseline_mm"]/(q/64.-cam["d_cx"])
    height=(rays@up)*z+desk
    span=((rays@forward)*z-d*np.cos(p))/dims[1]
    roof=(abs(height-dims[2])<1.)&(span>0.)&(span<1.)
    error=np.where(span<.48,amount,-amount)
    tinted["disp_q"]=np.where(roof,np.rint(q+error*64),q).astype("u2")
    return tinted


def challenge(meta):
    for i,(d,dims,yaw,delta) in enumerate(((575.,(187.,67.,101.),6.,.24),
                (672.,(188.,73.,116.),6.,.18),(575.,(187.,67.,101.),17.,.42))):
        sample=biased(meta["cam"],d,dims,yaw,delta)
        old,new=measure(meta,sample.tobytes())
        require(old["reason"]=="ambiguous_rear" and not old.get("box"),"changed stress input")
        if i<2:
            require(new.get("roof_mode")=="recovered" and "crossing" in new and
                 np.max(abs(np.asarray(new["box"]["dims"])-dims))<.4,"biased lid")
            for key,field,value in (("roof_proof","split",0),("roof_proof","normal_px",2.),
                    ("crossing","eye_gap_px",3.),("crossing","pairs",0)):
                bad=dict(new)
                bad[key]=dict(new[key],**{field:value})
                require(not proof.valid_record(bad),"bad evidence")
            print("accepted doublet",np.round(new["box"]["dims"],3))
        else:require("box" not in new,"unresolved ambiguity")
        for k in ("disp_q","conf","right"):
            failed=sample.copy()
            failed[k]=0
            require(not measure(meta,failed.tobytes())[1].get("box"),"incomplete support")
    for fill in ("poster","empty"):
        for angle in (-11.,0.,11.):
            x=scene(meta["cam"],fill=fill,roll=angle)
            require(not measure(meta,x.tobytes())[1].get("box"),"spurious object")
    print("PASS structured noise, two-eye correspondence, paper, rolled desk and missing support")


if __name__=="__main__":
    cv2.setNumThreads(1)
    require(cn.attach(),"build kernel")
    challenge(metadata())
    validate(metadata())
