"""Independent extent check on a nominated front face, with no size inputs.

The existing projection selects the face and delimits search bands. Refit all
three Q6 plane parameters without a desk or a vertical constraint. Observe
both ends of each span separately in each eye. No data output except numbers.
"""
from carton_stats import (audit,current,require,HTTPConnection,check,RESULTS,quote,stamp,
                          store,Counter,time,argparse,np)
from facet_survey import cv2,Path,sha
from geometry_v11 import panels as p,measure as m
from geometry_v11.panels import need
from udp_contest_v9 import reliable


def free_plane(data,cam,polygon):
    q,c=data[2:]
    mask=np.zeros(q.shape,"u1")
    cv2.fillConvexPoly(mask,np.rint(polygon).astype("i"),1)
    y,x=np.nonzero(cv2.erode(mask,np.ones((13,13),"u1"),borderValue=0))
    ok=reliable(q[y,x],c[y,x])
    need(ok.sum()>=max(60,.25*len(x)),"too_few_samples")
    a=np.column_stack((x[ok],y[ok],q[y[ok],x[ok]]/64.))
    n,z,sd=p.pencil(a,cam)
    need(sd<.50,"no_free_plane")
    uv=p.rays(a[:,:2],cam)
    residual=a[:,2]-cam["d_cx"]-cam["fx"]*cam["baseline_mm"]/z*(uv@n)
    kept=abs(residual)<max(3.*sd,.20)
    need(kept.mean()>.55,"mixed_q6")
    for j in [0,1]:
        need(np.ptp(a[kept,j])>.65*np.ptp(polygon[:,j]),"small_patch")
    return n,z,float(np.median(abs(residual[kept]))),int(kept.sum())


def edge(image,a,b):
    along=p.unit(b-a)
    normal=np.array([-along[1],along[0]])
    pts=a+np.linspace(.14,.86,41)[:,None]*(b-a)
    off=np.arange(-9.,9.01,.25)
    uv=pts[:,None,:]+off[None,:,None]*normal
    need(np.all(uv>=1.) and np.all(uv<np.array(image.shape[::-1])-2.),"edge_clipped")
    stripe=cv2.remap(image.astype("f"),uv.astype("f"),None,cv2.INTER_LINEAR)
    # Each scan chooses its own strongest derivative. Use subpixel
    # interpolation around it, then a robust line adjusted for tilt.
    filt=cv2.GaussianBlur(stripe,(13,1),2.5)
    slope=(filt[:,3:-1]-filt[:,1:-3])*2.
    strength=abs(slope)
    j=strength.argmax(1)
    i=np.arange(len(j))
    level=slope[i,j]
    signed=level*np.sign(np.median(level))
    ok=(signed>5.)&(j>0)&(j<slope.shape[1]-1)
    need(ok.sum()>=17,"weak_arc")
    i,j=i[ok],j[ok]
    left,mid,right=(strength[i,j+d] for d in (-1,0,1))
    bias=.125*(right-left)/np.maximum(1.e-5,2*mid-left-right)
    delta=off[j+2]+bias
    A=np.stack([(i-20.)/20.,np.ones(len(i))],1)
    beta=np.array([0.,np.median(delta)])
    for _ in range(4):
        err=delta-A@beta
        scale=max(.35,1.4826*np.median(abs(err)))
        w=1./(1.+(err/(2.25*scale))**2)**2
        beta=np.linalg.solve((A.T*w)@A,(A.T*w)@delta)
    match=abs(delta-A@beta)<1.0
    need(match.sum()>=15 and np.ptp(i[match])>=20,"scattered_arc")
    return pts[i[match]]+delta[match,None]*normal,float(beta[1])


def compare(plane,data,cam):
    q=np.array(plane["corners"])
    need(q.shape==(4,3) and np.isfinite(q).all(),"unknown_face")
    n,h,err,count=free_plane(data,cam,p.project(q,cam))
    # Resolve the observed image orientation; the length and height
    # are independent of which end is considered "left".
    def material(uv,eye):
        u=uv.copy()
        u[:,0]+=eye*cam["d_cx"]
        r=p.rays(u,cam)
        origin=np.array([cam["baseline_mm"]*eye,0.,0.])
        need(np.min(r@n)>.15,"grazing")
        return origin+r*((h-origin@n)/(r@n))[:,None]
    obs=[]
    for e,im in enumerate(data[:2]):
        uv=p.project(q,cam,e)
        edge_set=[]
        for j in range(4):
            a,d=edge(im,uv[j],uv[(j+1)%4])
            edge_set.append((material(a,e),d))
        tangents=[]
        for j,(a,d) in enumerate(edge_set):
            v=np.linalg.svd(a-a.mean(0),full_matrices=False)[2][0]
            axis=v if j%2==0 else np.cross(n,v)
            if axis@(q[1]-q[0])<0:axis=-axis
            tangents.append(axis)
        u=p.unit(np.median(tangents,axis=0))
        need(min(np.array(tangents)@u)>.985,"edge_orientation_conflict")
        v=p.unit(np.cross(n,u))
        if v@(q[3]-q[0])<0:v=-v
        edges=[np.median(a@(u if j%2 else v)) for j,(a,d) in enumerate(edge_set)]
        dims=[float(edges[1]-edges[3]),float(edges[2]-edges[0])]
        need(min(dims)>0,"invalid_span")
        obs.append(dict(size=dims,shifts=[d for a,d in edge_set]))
    return dict(free_h_mm=float(h),error_px=err,points=count,left_mm=obs[0]["size"],right_mm=obs[1]["size"],
                original_mm=plane["observed"],shifts_px=[x["shifts"] for x in obs])


def run(count):
    require(1<=count<=120,"exposures")
    cv2.setNumThreads(1)
    _,geom,_=current()
    h=HTTPConnection("127.0.0.1",18613,timeout=3.)
    last=""
    rows=[]
    start=time.monotonic()
    try:
        while len(rows)<count and time.monotonic()-start<30:
            h.request("GET","/live?carton=1&after="+quote(last,safe=""),headers={"X-OmniStereo":"osc9-v11"})
            r=h.getresponse();payload=r.read(3000000)
            if r.status==204 or (r.status==200 and r.getheader("Content-Type")=="application/json"):
                time.sleep(.02);continue
            require(r.status==200,"no live service")
            meta,planes=check(payload,geom)
            require(meta["key"]!=last,"duplicate")
            last=meta["key"]
            report=audit(meta)
            row=dict(id=report["id"],reason=report["reason"],checked=False)
            item=meta["shots"]["carton"]
            if item.get("plane"):
                try:row.update(compare(item["plane"],planes,meta["cam"]),checked=True)
                except m.NUMERIC as exc:row["issue"]=str(exc)[:60]
            rows.append(row)
            del planes,payload
    finally:h.close()
    kept=[r for r in rows if r["checked"]]
    stats={}
    print(len(kept),"/",len(rows),dict(Counter(r.get("issue",r["reason"]) for r in rows)))
    if kept:
        for k in ("original_mm","left_mm","right_mm","shifts_px","free_h_mm","error_px","points"):
            stats[k]=np.percentile([r[k] for r in kept],[5,50,95],axis=0).round(4).tolist()
            print(k,stats[k])
    root=RESULTS/("span_"+stamp());root.mkdir()
    src={v.name:sha(v) for v in [Path(__file__),Path(p.__file__)]}
    print(root.name,store(root/"numeric.json",dict(physical=True,accuracy_verified=False,
                       rows=rows,stats=stats,sources=src),True))


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("--count",type=int,default=48)
    run(**vars(parser.parse_args()))
