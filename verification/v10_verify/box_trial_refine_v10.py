"""Controlled development experiment only. Camera rays are synthetic, not FPGA.
No validation data, retained images, ground-truth input to the detector or network.
"""
from box_fixture_v10 import render,np
from geometry_v10 import box_reconstruct_v10 as bf, box_corner_v10 as corner, box_optics_v10 as optics, box_face_v10 as base
from box_station_v10 import ROOT
import time,json,hashlib,sys
from pathlib import Path
from datetime import datetime
H=Path(__file__).resolve().parent
def sources():
    return {p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in (
        H/'box_fixture_v10.py',H/'box_trial_refine_v10.py',Path(bf.__file__),Path(corner.__file__),Path(optics.__file__),Path(base.__file__))}
def cases():
    for angle in (-50,-42,-35,-25,25,35,42,50):
        for z in (12.,18.,25.):
            for name,dims in (("regular",(5.7,3.1,2.75)),("thin",(6.1,3.7,1.45)),("square",(4.7,4.6,3.4))):
                for noisy in [0,1]:
                    opt=dict(whd=dims,center=(.18,-.23,z),yaw=angle,pitch=(11 if noisy else -2),
                         roll=(-6 if noisy else 3),valid=.34 if noisy else .76,sigma=.24 if noisy else .10)
                    yield name+('_sparse' if noisy else '_dense'),opt
    for angle in (-52,-38,-15,0,12,37,49):
        for z in (12.,18.,25.):
            yield "single",dict(yaw=angle,front_only=True,center=(.2,.2,z))
    for mode in (0,1):
        for angle in (-42,-30,30,42):
            for z in (14.,22.):
                yield ("clipped" if mode==0 else "empty"),dict(yaw=angle,empty=bool(mode),center=(z*.49,.2,z))
def result(k,group,inputs):
    q,pair,truth=render(seed=k+382,**inputs)
    t=time.perf_counter()
    f=bf.detect(q,*pair)
    row=dict(k=k,group=group,inputs=inputs,front=truth["front"],near=truth["near"],usable=int(np.sum(q>0)),
        ms=round(1000*(time.perf_counter()-t),3),found=f is not None,full=False,observed=False)
    if f is None:return row
    side=f['side']
    row.update(n=f['n'],edges=f["edges"],cover=f["coverage"],border=f["clipped"],lengths=f["lengths"],
               steps=f["steps"],normal=f["axis"],sig=f["res"],observed=bool(side),full=bool(side and side['back']))
    if side:
        row.update(m=side['n'],rear=side["distance"],kedge=side["k"])
        expected=np.sort(truth["sz"])
        actual=np.sort(np.array([*f["lengths"],side["distance"]]))
        delta=abs(actual/expected-1)*100
        row.update(maxerr=round(float(max(delta)),4),err=np.round(delta,4).tolist())
    return row

def summary(rows):
    good=0
    for label in sorted(set(r["group"] for r in rows)):
        q=[a for a in rows if a["group"]==label]
        full=[a["maxerr"] for a in q if a["full"]]
        bad=label in ("empty","clipped","single")
        assert not (bad and full),str(label)+" spurious full model "+str([(r["k"],r["maxerr"]) for r in q if r["full"]])
        if not bad:good+=len(full)
        print(label,len(q),sum(a["found"] for a in q),sum(a["observed"] for a in q),len(full),
             "p50/p90/max err%",np.percentile(full,[50,90,100]).round(2).tolist() if full else None,flush=True)
    print('full',good,'of 144. ms p50,p95',np.percentile([a["ms"] for a in rows],[50,95]).round(2),flush=True)
def main():
    stamp=datetime.now().strftime("boxdev_%Y%m%d_%H%M%S_%f")
    path=ROOT/"board_test_kit/results_v10"/(stamp+".json")
    print(stamp,flush=True)
    cfg=sources()
    records=[result(k,g,r) for k,(g,r) in enumerate(cases())]
    assert cfg==sources() and len(records)==181
    with path.open("x",encoding="utf-8")as w:
        json.dump(dict(version=1,train=True,synthetic=True,source=cfg,n=len(records),rows=records),w,
               ensure_ascii=False,allow_nan=False,sort_keys=True,indent=2)
    print('sha256',hashlib.sha256(path.read_bytes()).hexdigest())
    summary(records)
if __name__=="__main__":main()
