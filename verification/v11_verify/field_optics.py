"""Natural-feature optical check. Independent of the FPGA disparity and the object solver.
No calibration fitting, labelled targets, images, point coordinates or descriptor files.
"""
from live_binding import (current,live,RESULTS,stamp,Path,store,require,stats,rates,sha,np,cv2,
                          Counter,time,threading,socket,CLOCK,SOURCE,reliable)
from geometry_v10 import vertical_fit as reg
from geometry_v10 import q6_regions
import argparse


def project(nodes,xy):
    uv=np.clip(xy,[0.,0.],[639.99,479.99])/16.
    j=uv.astype(int)
    u,v=j.T
    a,b=(uv-j).T[:,:,None]
    return (nodes[v,u]*(1-a)+nodes[v,u+1]*a)*(1-b)+(nodes[v+1,u]*(1-a)+nodes[v+1,u+1]*a)*b


def undo(blob,eye,raw):
    # Continuous interpolation of the bound, quantized Q12.4 command nodes.
    # The sensor validator independently checks the final rounded hardware mapping.
    nodes=np.frombuffer(blob,dtype="<i2").reshape(31,41,4)[:,:,2*eye:2*eye+2]/16.
    xy=raw.copy()
    for _ in range(12):xy+=raw-project(nodes,xy)
    residual=np.linalg.norm(raw-project(nodes,xy),axis=1)
    ok=((xy>[1.,1.])&(xy<[638.,478.])).all(axis=1)&(residual<.01)
    return xy,ok


def region(f):
    l,r,q,c=[np.ascontiguousarray(f[k]) for k in ("left","right","disp_q","conf")]
    valid=reliable(q,c)
    pairs=q6_regions.select(q6_regions.observe(l,r,q,c))
    # Coarse disparity support only. No feature locations enter the report.
    centre=np.zeros((480,640),bool)
    centre[120:360,160:480]=True
    def span(ix):
        v=q[ix]/64.
        if len(v)<1:return None
        counts=np.bincount(np.rint(v).astype(int),minlength=97)
        return dict(n=len(v),d=[round(float(x),3) for x in np.percentile(v,[10,25,50,75,90])],
                    mode=int(np.argmax(counts)))
    return dict(trusted=span(valid),strong=span(pairs),middle=span(centre&pairs),
                saturation=int(np.count_nonzero((l>=248)|(r>=248))))


def error(pair,f=None):
    if pair is None:return None
    a,b=pair
    if len(a)<3:return None
    d=a[:,0]-b[:,0]
    v=a[:,1]-b[:,1]
    r=dict(n=len(v),abs_y=stats(abs(v).tolist()),signed_y=stats(v.tolist()),
           positive_pct=100*float(np.mean(d>0)),dp=stats(d.tolist()),
           vertical_areas=[int(((a[:,1]>=i)&(a[:,1]<i+160)).sum()) for i in (0,160,320)])
    if f is not None:
        x,y=np.rint(a).astype(int).T
        q,c=f["disp_q"][y,x],f["conf"][y,x]
        good=reliable(q,c)
        e=q/64.-d
        r.update(valid=int(good.sum()),abs_q=stats(abs(e[good]).tolist()),
                 signed_q=stats(e[good].tolist()),within_1px=int((good&(abs(e)<1.)).sum()))
    return r


def inspect(f,blob):
    a=reg.candidates(f["raw_left"],f["raw_right"])
    b=reg.candidates(f["left"],f["right"])
    row=dict(id=f["frame_id"],tick=f["certificate"]["tick"],epoch=f["cfg_epoch"],
             crc=f["crc32"],regions=region(f),raw=error(a),actual=error(b,f))
    if a is not None and blob is not None:
        l,x=undo(blob,0,a[0])
        r,y=undo(blob,1,a[1])
        ok=x&y
        row.update(paired_before=error((a[0][ok],a[1][ok])),paired_grid=error((l[ok],r[ok]),f))
    return row


def aggregate(samples):
    out={}
    for key in ("raw","paired_before","paired_grid","actual"):
        subset=[v[key] for v in samples if v.get(key)]
        if not subset:continue
        out[key]=dict(usable=len(subset),n=sum(s["n"] for s in subset),
          med_abs_y=stats([s["abs_y"]["p50"] for s in subset]),
          p95_abs_y=stats([s["abs_y"]["p95"] for s in subset]),
          med_signed_y=stats([s["signed_y"]["p50"] for s in subset]),
          height_counts=np.sum([s["vertical_areas"] for s in subset],axis=0).tolist())
        if "valid" in subset[0]:
            total=sum(v["valid"] for v in subset)
            out[key].update(med_abs_q=stats([v["abs_q"]["p50"] for v in subset if v["abs_q"]]),
                            valid=total,within_1px=sum(v["within_1px"] for v in subset))
    return out


def run(n):
    binding,geom,grid=current()
    d=RESULTS/("alignment_"+stamp())
    d.mkdir()
    print(d.name,flush=True)
    store(d/"source.json",dict(binding=binding,entry=sha(Path(__file__)),matcher=sha(Path(reg.__file__)),
                               count=n,hardware=True,ground_truth=False))
    samples=[]
    rxrows=[]
    start=time.perf_counter()
    with live(geom,grid) as rx:
        while len(samples)<n:
            now=time.perf_counter()
            if now-start>n*2+10 or rx.closed:raise RuntimeError(rx.failure or str(rx.dec.counts))
            _,ring,_,_=rx.read(now)
            if ring and (not samples or ring[-1]["frame_id"]!=samples[-1]["id"]):
                rxrows.extend(rx.drain()[0])
                samples.append(inspect(ring[-1],grid))
            time.sleep(.035)
    rxrows.extend(rx.drain()[0])
    out=aggregate(samples)
    for k,v in out.items():print(k,v["n"],v["med_abs_y"]["p50"],v["p95_abs_y"]["p50"],v["height_counts"],v.get("med_abs_q"))
    print("SUPPORT",samples[-1]["regions"])
    sig=store(d/"results.json",samples)
    store(d/"summary.json",dict(stats=out,results=sig,udp=dict(rx.dec.counts),failure=rx.failure,
                                rate=rates(rxrows,time.perf_counter()-start)))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--count",type=int,default=15)
    a=p.parse_args()
    require(1<=a.count<=90,"sample count")
    run(a.count)
