"""Physical plane consistency on separated subsets. No images, labels or calibration changes."""
from live_binding import (current,live,RESULTS,Path,stats,rates,stamp,store,time,np,sha,require,
                          mi,reliable,cv2)
from geometry_v11 import measure,face_native,support_profile
from collections import Counter
import argparse

KEYS=("native","center","peak","axes")
Y,X=np.indices((480,640),dtype="i")
# Draw the affine plane on diagonally alternating 32 px blocks. Do not
# count training pixels or the four pixels immediately outside those tiles.
TRAIN=((X//32+Y//32)%2==0)
INNER=(X%32>=4)&(X%32<28)&(Y%32>=4)&(Y%32<28)
BASIS=np.stack(((X-320)/640.,(Y-240)/480.,X*0.+1.),axis=-1)


def fit_plane(q,train):
    # Huber IRLS initialized from native samples, no quality tier used here.
    b=BASIS[train]
    a=q[train].astype(float)/64.
    if len(a)<240 or np.ptp(b[:,0])<.06 or np.ptp(b[:,1])<.06:return None
    # A 3x3 Gram solve is bounded even on a large primary face.
    good=np.ones(len(a))
    for _ in range(5):
        z=b.T*good
        gram=z@b
        if np.linalg.cond(gram)>1.e5:return None
        plane=np.linalg.solve(gram,z@a)
        error=abs(a-b@plane)
        good=.25/np.maximum(error,.25)
    if np.median(error)>.5:return None
    return plane


def diagnostics(f,geom):
    start=time.perf_counter()
    inference=face_native.current(f,geom)
    q,c=f["disp_q"],f["conf"]
    usable=reliable(q,c)
    model=support_profile.reference(q,c)
    if geom.wire.epoch==98:
        require(np.array_equal(model,c&1),"E98 flag mismatch")
        model=c&1!=0
    mask=[usable,usable&(c&64!=0),usable&(c&192==192),model]
    report=dict(frame=measure.identity(f),scalar_source="wire" if geom.wire.epoch==98 else "prospective",
                coverage={k:int(v.sum()) for k,v in zip(KEYS,mask)},reason=inference["reason"])
    if not inference.get("plane"):return report
    p=inference["plane"]
    poly=np.zeros(q.shape,"u1")
    cv2.fillConvexPoly(poly,np.rint(p["left"]).astype("i"),1)
    face=cv2.erode(poly,np.ones((23,23),"u1"),borderType=cv2.BORDER_CONSTANT,borderValue=0)>0
    ref=fit_plane(q,face&TRAIN&INNER&usable)
    test=face&(~TRAIN)&INNER
    if ref is None or test.sum()<240:
        return dict(report,reason="unusable_plane")
    err=np.abs(q[test]/64.-BASIS[test]@ref)
    evaluation={}
    for k,v in zip(KEYS,mask,strict=True):
        e=err[v[test]]
        evaluation[k]=dict(n=int(len(e)),above1=int((e>1.).sum()),
                           above025=int((e>.25).sum()),accurate=int((e<=.1).sum()),
                           abs_sum=float(e.sum()),p90=float(np.percentile(e,90)) if len(e) else None)
    return dict(report,evaluation=evaluation,n=int(len(err)),measured_z=p["xyz"][2],
                ms=1000.*(time.perf_counter()-start))


def summarize(rows):
    total=sum(r["n"] for r in rows if "evaluation" in r)
    out={}
    for k in KEYS:
        keep=sum(r["coverage"][k] for r in rows)
        vals=[r["evaluation"][k] for r in rows if "evaluation" in r]
        def add(name):return sum(v[name] for v in vals)
        n=add("n")
        out[k]=dict(all_pct=100*keep/(307200*len(rows)),face_pct=100.*n/total if total else None,
                    area=total,samples=n,over1=100.*add("above1")/n if n else None,
                    over025=100.*add("above025")/n if n else None,
                    tight_pct=100.*add("accurate")/total if total else None,
                    p90_across_frames=stats([r["p90"] for r in vals if r["p90"] is not None]),
                    residual=add("abs_sum")/n if n else None)
    return out


def run(seconds):
    binding,geom,grid=current()
    require(binding["epoch"] in (97,98) and face_native.attach(),"bind current E97 or E98")
    require(10<=seconds<=180,"duration")
    dest=RESULTS/("plane_check_"+stamp())
    dest.mkdir()
    print(dest.name,flush=True)
    meta=dict(binding=binding,script=sha(Path(__file__)),source=sha(face_native.SOURCE),
              binary=sha(face_native.MODULE),reader=mi.version(),seconds=seconds,
              method=sha(Path(support_profile.__file__)),truth=False)
    store(dest/"start.json",meta)
    rows,obs=[],[]
    start=time.perf_counter()
    with live(geom,grid,tap=True) as rx:
        while time.perf_counter()-start<seconds and not rx.closed:
            obs.extend(rx.drain()[0])
            if rx.dec.fifo:rows.append(diagnostics(rx.dec.fifo.popleft(),geom))
            else:time.sleep(.001)
    dt=time.perf_counter()-start
    obs.extend(rx.drain()[0])
    while rx.dec.fifo:rows.append(diagnostics(rx.dec.fifo.popleft(),geom))
    ref={(r["frame_id"],r["crc32"],str(r["certificate"]["tick"])) for r in obs}
    seen={(r["frame"]["id"],r["frame"]["crc"],r["frame"]["tick"]) for r in rows}
    require(len(ref)==len(obs) and len(seen)==len(rows) and seen<=ref and rows and not rx.failure,"stream")
    summary=summarize(rows)
    h=store(dest/"scalars.json",rows)
    result=dict(meta=meta,evidence=h,observed=len(obs),checked=len(rows),missed=len(ref-seen),
        reasons=Counter(r["reason"] for r in rows),confirmed=sum("evaluation" in r for r in rows),
        timing=rates(obs,dt),summary=summary,raw=dict(rx.dec.counts),
        z_mm=stats([r["measured_z"] for r in rows if "evaluation" in r]),
        cost_ms=stats([r["ms"] for r in rows if "evaluation" in r]))
    store(dest/"report.json",result)
    print({k:result[k] for k in ("observed","checked","confirmed","reasons","z_mm","cost_ms")})
    for k,v in summary.items():
        print(k,*[round(v[t],5) if v[t] is not None else None for t in
            ("all_pct","face_pct","over1","over025","tight_pct","residual")])
    require(seen==ref,"audit did not keep up")


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--seconds",type=int,default=20)
    run(p.parse_args().seconds)
