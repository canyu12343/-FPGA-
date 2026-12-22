"""Analytic dual-view fixtures for the native parcel solver. No board access."""
from dev_pixels import np,cv2,require
from udp_contest_v9 import DTYPE
from geometry_v11 import parcel_native as native,carton_now


def metadata():
    return dict(cam=dict(fx=600.,fy=600.,cx=319.5,cy=239.5,baseline_mm=30.,d_cx=0.),
                dim=False,loc_ok=True,loc_error=0)


def scene(cam,center=0.,pitch=24.,yaw=0.,dims=(157.,83.,114.),dist=529.,
          desk=310.,level=(50,215,120,90),fill="box",roll=0.,flank=0.,printing=False):
    y,x=np.mgrid[:480,:640]
    pitch,yaw,roll=np.radians([pitch,yaw,roll])
    cr,sr=np.cos(roll),np.sin(roll)
    up=np.array([sr*np.cos(pitch),-cr*np.cos(pitch),-np.sin(pitch)])
    cross=np.array([cr,sr,0.])
    away=np.cross(up,cross)
    axis=cross*np.cos(yaw)+away*np.sin(yaw)
    depth=np.cross(up,axis)
    basis=np.stack([up,axis,depth])
    size=np.array([dims[2],*dims[:2]])
    origin=cross*center+away*dist-desk*up-.5*dims[0]*axis
    raw=np.zeros(x.shape,DTYPE)
    for k,side in enumerate(("left","right")):
        eye=np.array([cam["baseline_mm"]*k,0.,0.])
        rays=np.stack(((x-cam["cx"]+k*cam["d_cx"])/cam["fx"],
                       (y-cam["cy"])/cam["fy"],np.ones_like(x)),axis=2)
        local=rays@basis.T
        # For a rolled rig the right pinhole has a different signed distance
        # to the physical desk. Both eyes intersect the same world plane.
        floor=(-desk-np.dot(eye,up))/np.minimum(-1.e-8,local[:,:,0])
        first=(basis@(origin-eye))/np.where(abs(local)<1.e-10,1.e-10,local)
        second=(basis@(origin-eye)+size)/np.where(abs(local)<1.e-10,1.e-10,local)
        starts=np.minimum(first,second)
        entry=starts.max(2)
        mask=(entry>0.)&(entry<floor)&(entry<np.maximum(first,second).min(2))
        labels=np.take([2,3,1],starts.argmax(2))
        grey=np.full(x.shape,level[0],"u1")
        if fill!="empty":grey[mask]=np.take(level,labels[mask])
        if (flank or printing) and fill!="empty":
            # Draw tape on the actual planes. Apply independently in each
            # optical view, without changing any Q6 code.
            hit=entry[...,None]*local+basis@(eye-origin)
            below=size[0]-hit[...,0]
            if flank:
                paint=mask&(((labels==1)&(below<flank))|((labels==2)&(hit[...,2]<flank)))
                grey[paint]=25
            if printing:
                if printing!="lid":
                    grey[mask&(labels==1)&(abs(below-.25*size[0])<1.5)]=20
                if printing!="front":
                    grey[mask&(labels==2)&(abs(hit[...,2]-.64*size[2])<4.)]=20
        raw[side]=cv2.GaussianBlur(grey,(5,5),.85)
        raw["raw_"+side]=raw[side]
        if not k:
            Z=np.where(mask,entry,floor) if fill=="box" else floor
            codes=np.rint(64.*(cam["d_cx"]+cam["fx"]*cam["baseline_mm"]/Z))
            raw["disp_q"]=np.where((codes>0)&(codes<6144),codes,65535).astype("<u2")
            raw["conf"]=np.where(raw["disp_q"]==65535,0,130)
    return raw


def endpoint(raw,meta):
    import types,threading
    from geometry_v11 import dashboard,parcel_route,parcel_stream
    field=dict(epoch=97,generation=34,cal=122,id=25,tick="98365",crc=31)
    ctx=dict(generation=34,calib_id=122,cfg_epoch=97)
    desk=dict(phase="off",revision=4)
    pipe=types.SimpleNamespace(parcel_solver=parcel_route.solve,
            rx=types.SimpleNamespace(failure="",closed=False),stop=threading.Event(),
            auto_desk=types.SimpleNamespace(state=lambda:dict(desk),engaged=lambda:desk["phase"]!="off"),
            follow=types.SimpleNamespace(active=lambda:False))
    request=parcel_stream.Stream(pipe,dashboard.FRESH)
    def solve():
        out,buf=request.read("")
        if out is not None:
            require(buf is raw,"changed optical data")
            a=out["shots"]["carton"]
            require(a["frame"]==field and a["key"]=="live:25" and not a["inherited_dimensions"]
                    and a["accuracy_verified"] is False and a["engine"]=="native_boundary","carton identity")
        return out
    state=dict(meta,age_ms=0.,key="live:25",frame=field,rx_generation=70,desk=dict(desk))
    pipe.get=lambda *a,**kw:(state,raw)
    pipe.latest=lambda :(70,ctx,0,{})
    status=solve()
    require(status["shots"]["carton"].get("box"),"missing carton")
    require(not status["shots"]["carton"]["shared"] and solve()["shots"]["carton"]["shared"],
            "same-exposure readers")
    for key in ("crc","id","tick"):
        prev=field[key]
        field[key]=str(int(prev)+1) if key=="tick" else prev+1
        require(not solve()["shots"]["carton"]["shared"],"borrowed from different exposure")
        field[key]=prev
        require(not solve()["shots"]["carton"]["shared"],"changed identity")
    for key in ("generation","cfg_epoch","calib_id"):
        ctx[key]+=1
        require(solve() is None,"stale calibration returned")
        ctx[key]-=1
    desk["revision"]+=1
    require(solve() is None,"changed desk mode")
    desk["revision"]-=1
    pipe.follow.active=lambda:True
    require(solve() is None,"tracking started during solve")
    pipe.follow.active=lambda:False
    state.update(rx_generation=69)
    require(solve() is None,"stale receiver returned")
    state.update(rx_generation=70,age_ms=400.)
    require(solve() is None,"stale result returned")


def run():
    from geometry_v11 import parcel_route,panels
    cv2.setNumThreads(1)
    require(native.attach(),"build parcel kernel")
    meta=metadata()
    cam=meta["cam"]
    for options in ({},{"pitch":28.},{"pitch":20.},{"yaw":-6.},{"center":-50.},
                    {"dims":(197.,48.,94.)},{"dims":(217.,99.,125.),"dist":720.}):
        raw=scene(cam,**options).tobytes()
        res=parcel_route.solve(meta,raw)
        box=res.get("box")
        require(box and not box["accuracy_verified"] and res["engine"]=="native_boundary"
                and res["relief"]["cells"]>=4 and res["lid"]["rear_cells"]>=2,"missing 3D")
        dims=np.asarray(options.get("dims",(157.,83.,114.)))
        require(np.max(abs(dims-box["dims"]))<3.,"wrong dimensions")
        require(res==parcel_route.solve(meta,raw),"non-repeatable")
        corners=np.asarray(box["corners"])
        for k,side in enumerate(("left","right")):
            require(np.allclose(panels.project(corners,cam,k),box[side]),"optical mismatch")
        carton_now.front(corners[[0,2,3,1]],carton_now.decoded(raw),cam)
    raw=scene(cam)
    buf=raw.tobytes()
    endpoint(buf,meta)
    for changes in (dict(dim=True),dict(loc_ok=False),dict(loc_error=1)):
        res=parcel_route.solve(dict(meta,**changes),buf)
        require("plane" not in res and "box" not in res,"invalid metadata accepted")
    for data,camera in ((buf[1:],cam),(buf+b"a",cam),(buf,dict(cam,fx=np.nan)),
                        (buf,dict(cam,baseline_mm=0.))):
        try:native.call(data,camera)
        except (ValueError,RuntimeError):continue
        raise ValueError("accepted invalid data")
    for opts in (dict(fill="poster"),dict(fill="empty"),dict(center=-295.),dict(center=310.)):
        z=parcel_route.solve(meta,scene(cam,**opts).tobytes())
        require(not z.get("box") and not z.get("plane"),"spurious parcel "+str(opts))
    for name in ("disp_q","conf","right","shift","invalid"):
        x=raw.copy()
        if name=="shift":x["right"]=np.roll(raw["right"],60,axis=1)
        elif name=="invalid":x["disp_q"]=65535
        else:x[name]=0
        z=parcel_route.solve(meta,x.tobytes())
        require(not z.get("box"),"untrusted geometry "+name)
    print("PASS analytic VGA stereo, 7 solids, printed floor, empty, two cuts, missing evidence, bad profile and frame fencing")


if __name__=="__main__":run()
