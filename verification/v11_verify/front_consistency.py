"""Same-exposure front-span checks. Returns evidence only, never a replacement depth.

Fit an unconstrained plane to reliable FPGA Q6 samples. Observe the two
lateral edges independently in each eye. Test predicted plane disparities
against printed texture without propagating photometric shifts to the model.
No scene dimensions, matching ground truth, or input pixels are written.
"""
from face_crosscheck import (free_plane,edge,audit,current,check,require,HTTPConnection,
    quote,stamp,store,RESULTS,time,np,cv2,Path,sha,m,p,need,Counter,argparse)
from udp_contest_v9 import reliable

SCALES=(.96,.98,1.,1.02,1.04)


def spans(corners,data,cam,n,h):
    a=corners[1]-corners[0]
    u=p.unit(a-n*(a@n))
    out=[]
    for eye,image in enumerate(data[:2]):
        xy=p.project(corners,cam,eye)
        o=np.array([eye*cam["baseline_mm"],0.,0.])
        offsets=[]
        ends=[]
        for l,r in ((0,3),(1,2)):
            pts,center=edge(image,xy[l],xy[r])
            pts[:,0]+=eye*cam["d_cx"]
            rays=p.rays(pts,cam)
            need(np.min(rays@n)>.15,"grazing")
            xyz=o+rays*((h-o@n)/(rays@n))[:,None]
            ends.append(float(np.median(xyz@u)))
            offsets.append(center)
        width=ends[1]-ends[0]
        need(np.isfinite(width) and width>0,"bad_span")
        out.append([width,*offsets])
    return dict(span_mm=[v[0] for v in out],offsets_px=[v[1:] for v in out])


def pixels(polygon,data):
    q,c=data[2:]
    mask=np.zeros(q.shape,"u1")
    cv2.fillConvexPoly(mask,np.rint(polygon).astype("i"),1)
    y,x=np.nonzero(cv2.erode(mask,np.ones((17,17),"u1"),borderValue=0))
    ok=reliable(q[y,x],c[y,x])
    need(ok.sum()>=max(200,.3*len(y)),"no_interior")
    pts=np.column_stack((x[ok],y[ok]))
    # Fixed uniform sample, independent of texture and of proposal scale.
    if len(pts)>6000:pts=pts[np.floor(np.arange(6000)*len(pts)/6000.).astype("i")]
    return pts


def texture(uv,data,cam,n,h):
    """Profile a single global radiometric gain and offset for each test."""
    l,r=data[:2]
    ref=l[uv[:,1],uv[:,0]].astype(float)
    ref-=ref.mean()
    need(np.std(ref)>4.,"weak_texture")
    base=uv.astype(float)
    q=p.rays(base,cam)@n*cam["fx"]*cam["baseline_mm"]/h
    displaced=np.repeat(base[None,:,:],len(SCALES),axis=0)
    displaced[:,:,0]-=cam["d_cx"]+q[None,:]/np.asarray(SCALES)[:,None]
    need(np.min(displaced)>=2 and np.max(displaced-np.array(r.shape[::-1]))<-3,"clipped_projection")
    right=cv2.remap(r.astype("f"),displaced.astype("f"),None,cv2.INTER_LINEAR).astype(float)
    centered=right-right.mean(axis=1,keepdims=True)
    denom=np.sum(centered**2,axis=1)
    need(np.min(denom)>len(ref)*4.**2,"weak_right")
    gain=(centered@ref)/denom
    need(np.isfinite(gain).all() and np.all(gain>0.),"reverse_contrast")
    rmse=np.sqrt(np.mean((ref-gain[:,None]*centered)**2,axis=1))
    # Test the predicted right exposure at exactly the FPGA plane. A
    # linearized image alignment diagnostic also separates vertical error
    # from horizontal error without a stereo search or disparities output.
    pos=displaced[2].astype("f").reshape(-1,1,2)
    gradients=[]
    for direction in ((1,0),(0,1)):
        grad=cv2.Scharr(r,cv2.CV_32F,*direction,scale=1./32.)
        gradients.append(cv2.remap(grad,pos,None,cv2.INTER_LINEAR).ravel())
    A=np.column_stack((*gradients,centered[2],np.ones(len(ref))))
    scale=np.linalg.norm(A,axis=0)
    need(np.min(scale)>.1 and np.linalg.cond(A/scale)<100.,"weak_orientation")
    w=np.ones(len(A))
    for _ in range(4):
        beta=np.linalg.solve((A.T*w)@A,(A.T*w)@ref)
        residual=ref-A@beta
        sigma=max(1.,1.4826*np.median(abs(residual)))
        w=1./(1.+(residual/(2.5*sigma))**2)
    need(beta[2]>.15 and np.isfinite(beta).all(),"no_radiometric_fit")
    return dict(scale_rmse=rmse.tolist(),linear_xy_px=(beta[:2]/beta[2]).tolist(),
                gain=float(gain[2]),texture=float(ref.std()),count=len(uv))


def compare(plane,data,cam):
    a=np.asarray(plane["corners"],float)
    need(a.shape==(4,3) and np.isfinite(a).all() and min(a[:,2])>0.,"missing_corners")
    xy=p.project(a,cam)
    n,h,error,count=free_plane(data,cam,xy)
    nh=p.unit(np.cross(a[1]-a[0],a[3]-a[0]))
    if nh@n<0.:nh=-nh
    hh=nh@a.mean(axis=0)
    center=a.mean(axis=0)
    ratio=float(h/(center@n))
    need(hh>0. and np.isfinite(ratio) and ratio>0.,"plane_behind")
    val=dict(model_mm=float(np.linalg.norm(a[1]-a[0])),center_ratio=ratio,
             tilt_deg=float(np.degrees(np.arccos(np.clip(nh@n,-1.,1.)))),
             q6_mad_px=error,points=count)
    try:
        val.update(spans(a,data,cam,n,h))
        val["constrained_span_mm"]=spans(a,data,cam,nh,hh)["span_mm"]
        val["tilt_effect_mm"]=(np.array(val["span_mm"])-val["constrained_span_mm"]).tolist()
        val["edge_effect_mm"]=(np.array(val["constrained_span_mm"])-val["model_mm"]).tolist()
    except m.NUMERIC as exc:val["edge_issue"]=str(exc)[:60]
    try:
        uv=pixels(xy,data)
        for key,v,z in (("q6",n,h),("model",nh,hh)):
            val[key]=texture(uv,data,cam,v,z)
    except m.NUMERIC as exc:val["optical_issue"]=str(exc)[:60]
    return val


def summarize(rows):
    stats=dict(n=len(rows),reasons=dict(Counter(r["reason"] for r in rows)))
    for key in ("issue","edge_issue","optical_issue"):
        stats[key]=dict(Counter(r[key] for r in rows if key in r))
    for k in ("model_mm","span_mm","constrained_span_mm","tilt_effect_mm","edge_effect_mm","offsets_px","center_ratio","tilt_deg","q6_mad_px","points"):
        values=[r[k] for r in rows if k in r]
        if values:stats[k]=dict(n=len(values),p=np.percentile(values,[5,50,95],axis=0).round(5).tolist())
    for tag in ("q6","model"):
        a=[r[tag] for r in rows if tag in r]
        if not a:continue
        stats[tag]=dict(n=len(a),**{k:np.percentile([z[k] for z in a],[5,50,95],axis=0).round(5).tolist()
            for k in ("scale_rmse","linear_xy_px","gain","texture")})
        stats[tag]["best"]=[int(v) for v in np.bincount(
            np.argmin([s["scale_rmse"] for s in a],axis=1),minlength=len(SCALES))]
    return stats


def run(count):
    require(1<=count<=240,"exposures")
    cv2.setNumThreads(1)
    _,geom,_=current()
    h=HTTPConnection("127.0.0.1",18613,timeout=3.)
    last=""
    rows=[]
    seen=set()
    start=time.monotonic()
    try:
        while len(rows)<count and time.monotonic()-start<60.:
            h.request("GET","/live?carton=1&after="+quote(last,safe=""),headers={"X-OmniStereo":"osc9-v11"})
            r=h.getresponse()
            payload=r.read(3000000)
            if r.status==204 or (r.status==200 and r.getheader("Content-Type")=="application/json"):
                time.sleep(.018)
                continue
            require(r.status==200,"no live service")
            meta,planes=check(payload,geom)
            require(meta["key"] not in seen,"repeated exposure")
            last=meta["key"]
            seen.add(last)
            report=audit(meta)
            row={k:report[k] for k in ("id","tick","generation","reason","engine")}
            item=meta["shots"]["carton"]
            if item.get("plane"):
                try:row.update(compare(item["plane"],planes,meta["cam"]))
                except m.NUMERIC as exc:row["issue"]=str(exc)[:60]
            rows.append(row)
            del planes,payload
    finally:h.close()
    require(len(rows)==count,"interrupted")
    # No samples combined through a generation change or across methods.
    groups={}
    for row in rows:
        key=str(row["generation"])+"/"+row["engine"]
        groups.setdefault(key,[]).append(row)
    stats={k:summarize(a) for k,a in groups.items()}
    root=RESULTS/("front_"+stamp())
    root.mkdir()
    print(root.name,stats)
    src={v.name:sha(v) for v in (Path(__file__),Path(__file__).with_name("face_crosscheck.py"),Path(p.__file__))}
    print(store(root/"numeric.json",dict(physical=True,accuracy_verified=False,
                rows=rows,stats=stats,sources=src,scales=SCALES),True))


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("--count",type=int,default=96)
    run(**vars(parser.parse_args()))
