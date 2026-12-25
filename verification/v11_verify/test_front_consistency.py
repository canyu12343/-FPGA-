"""Metric-free interior consistency tests and a lateral silhouette counterexample."""
from front_consistency import compare,p,cv2,require,np,m
from test_roof import metadata,frame,measure,cn,poses


def printed(dc,dx=0.,dy=0.):
    cam=dict(fx=600.,fy=605.,cx=164.,cy=120.,baseline_mm=30.,d_cx=dc)
    x,y=np.meshgrid(np.arange(320),np.arange(240))
    def sample(u,v):
        ink=168+35*np.cos(.23*u+.085*v)-24*np.sin(.34*v)+12*np.cos(.51*u-.39*v)
        active=(u>=75)&(u<=250)&(v>=55)&(v<=185)
        return cv2.GaussianBlur(np.rint(np.where(active,ink,40.)).astype("u1"),(5,5),.8)
    z=600.
    uv=np.array([[74.5,185.5],[250.5,185.5],[250.5,54.5],[74.5,54.5]])
    plane=dict(corners=p.rays(uv,cam)*z)
    left=sample(x,y)
    right=sample(x+30.+dc-dx,y-dy)
    q=np.full_like(left,round((30.+dc)*64),dtype=np.uint16)
    c=np.full_like(left,239)
    return plane,(left,right,q,c),cam


def side_effect(cam,angle):
    from test_parcel_kernel import scene
    pitch,yaw=np.radians([24.,angle])
    up=np.array([0.,-np.cos(pitch),-np.sin(pitch)])
    r=np.array([1.,0.,0.])
    away=np.cross(up,r)
    u=r*np.cos(yaw)+away*np.sin(yaw)
    d=529.
    L,W,H=157.,47.,100.
    origin=away*d-310.*up-.5*L*u
    a=np.array([origin,origin+L*u,origin+L*u+H*up,origin+H*up])
    grey=scene(cam,pitch=24.,yaw=angle,dist=d,desk=310.,dims=(L,W,H),level=(40,210,150,210))
    result=compare(dict(corners=a),decode(grey.tobytes()),cam)
    return np.asarray(result.get("span_mm",[]))-L


def run():
    cv2.setNumThreads(1)
    for dc in (0.,2.,-3.):
        args=printed(dc)
        v=compare(*args)
        require(np.max(np.abs(np.array(v["span_mm"])-176.))<.1 and
            abs(v["center_ratio"]-1.)<1.e-7 and np.argmin(v["q6"]["scale_rmse"])==2 and
            max(abs(np.array(v["model"]["linear_xy_px"])))<.01,"nominal reprojection")
        shifted=compare(*printed(dc,.27,-.19))
        require(np.max(np.abs(np.array(shifted["q6"]["linear_xy_px"])-[.27,-.19]))<.05,
                "shift direction")
        plane,(l,r,q,c),cam=args
        c[:]=0
        try:compare(plane,(l,r,q,c),cam)
        except m.NUMERIC as err:require(str(err)=="too_few_samples","mask")
        else:raise AssertionError("missing depth")
        c[:]=239
        l[:]=150
        require(compare(plane,(l,r,q,c),cam).get("optical_issue")=="weak_texture","flat")
    require(cn.attach(),"kernel unavailable")
    meta=metadata()
    summary=[]
    for i,opt in enumerate(poses()):
        buf=frame(i,opt,meta["cam"])
        _,out=measure(meta,buf)
        if not out.get("box"):continue
        pixels=decode(buf)
        try:v=compare(out["plane"],pixels,meta["cam"])
        except m.NUMERIC:continue
        if "span_mm" in v:
            # Known test dimensions enter only after all projections are fitted.
            summary.append([v["model_mm"]-opt["dims"][0],*(np.asarray(v["span_mm"])-opt["dims"][0])])
    a=np.abs(np.array(summary))
    require(len(a)>0,"no independent spans")
    print("analytic supported",len(a),"of",i+1,"model,left,right absolute error mm",
            np.percentile(a,[50,95,100],axis=0).round(4).tolist())
    require(len(a)>=25 and np.max(a)<2.,"nominal lateral error")
    # Isolate the boundary rule. Even given exact front-plane coordinates,
    # one continuous white surface can extend to the rear of the side wall.
    wrong=side_effect(meta["cam"],15.)
    require(wrong.shape==(2,) and min(wrong)>2.,"silhouette counterexample missing")
    print("uniform side overestimate mm",wrong.round(4).tolist())
    print("PASS")


def decode(buf):
    from geometry_v11.carton_now import decoded
    return decoded(buf)


if __name__=="__main__":run()
