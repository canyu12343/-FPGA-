"""Optical hypotheses for a current verified plane, no image retention."""
from live_binding import (current,live,RESULTS,WORK,stamp,sha,store,require,Path,np,cv2,time,stats,rates)
from geometry_v11 import fold,stationary,fixed_session as fs,measure as m
from collections import Counter
import argparse


def artificial(t,paint,eye):
    """Independent perspective projection of two uniformly lit polygons."""
    cam=dict(fx=600.,fy=600.,cx=318.,cy=216.,baseline_mm=31.,d_cx=.2)
    L,H=150.,68.
    z=480.
    D=56.
    y=D*z/(z+t)
    x=-62.
    s=z/cam["fx"]
    def line(v,d):
        return np.array([[x,v,d],[x+L,v,d]])
    outer=line(y,z)
    crease=line(D,z)
    bottom=line(D+H,z)
    outline=np.vstack([outer,bottom[::-1]])
    face=dict(n=np.r_[0.,0.,1.],scale=s,corners=outline)
    back=line(D,z+t) if not paint else outer
    card=np.full((1920,2560),46,np.uint8)
    for pts,col in ((np.vstack([back,crease[::-1]]),226),(np.vstack([crease,bottom[::-1]]),142)):
        v=(pts[:,:2]-[eye*cam["baseline_mm"],0.])*600./pts[:,2,None]+[318.-eye*.2,216.]
        cv2.fillConvexPoly(card,np.int32(np.rint(v*4+1.5)),col)
    img=cv2.resize(cv2.GaussianBlur(card,(0,0),4.1),(640,480),interpolation=cv2.INTER_AREA)
    return fold.aperture(face,2,cam,eye,img)


def controls():
    for t in (36.,65.,95.):
        for eye in (0,1):
            a=artificial(t,False,eye)
            b=artificial(t,True,eye)
            print(t,eye,'object',*[round(a[k]["t"],3) for k in ("linked","free")],
                  'paint',*[round(b[k]["t"],3) for k in ("linked","free")])
            require(abs(a["profile"]["thickness_mm"]/t-1.)<.12,"incorrect radiometric unit")
            require(abs(a["linked"]["t"]/t-1.)<.12 and abs(a["free"]["t"]/t-1.)<.20,
                    "incorrect projected corner")
            require(abs(b["free"]["t"])<t*.2,"painted line looks like a box")
    print("PASS geometric vs printed fold")


def run(count):
    binding,geom,grid=current()
    cam=m.camera(geom)
    dest=RESULTS/("fold_"+stamp())
    dest.mkdir()
    print(dest.name,flush=True)
    files=[Path(__file__),Path(fold.__file__),Path(fold.ribbon.__file__),Path(fold.hull.__file__)]
    code={s.name:sha(s) for s in files}
    n=0
    rows=[]
    last=0
    received=[]
    start=time.perf_counter()
    with live(geom,grid) as rx:
        while n<count:
            require(not rx.closed and time.perf_counter()-start<max(35.,count*5),"incomplete_trial")
            gen,frames,_,_=rx.read(time.perf_counter())
            received.extend(rx.drain()[0])
            if len(frames)<8 or frames[0]["seconds"]<=last:
                time.sleep(.005)
                continue
            f=frames[-1]
            last=f["seconds"]
            n+=1
            a=dict(end=m.identity(f),start=m.identity(frames[0]))
            try:
                fs.observe(frames,geom)
                raw=geom.check(f)["proposal"]
                require(raw is not None,"no_hardware")
                d,check=stationary.consensus(frames,geom)
                a.update(fold.estimate(d,cam,raw))
            except m.NUMERIC as e:a["failed"]=str(e)[:80]
            rows.append(a)
            del f,frames
    received.extend(rx.drain()[0])
    require(not rx.failure and code=={s.name:sha(s) for s in files},"changed trial")
    h=store(dest/"hypotheses.json",rows)
    all_eyes=[eye for v in rows for r in v.get("angles",[]) for eye in r.get("eyes",[])]
    report={k:[stats([a[k][c] for a in all_eyes]) for c in ("t","gap","loss","no_side","at_phot")]
            for k in ("linked","free")}
    report.update(incidence=stats([r["view_angle"] for r in all_eyes]),
                  phot=stats([r["profile"]["thickness_mm"] for r in all_eyes]),
                  inferred=stats([r["thickness_mm"] for v in rows for r in v.get("original",[])]),
                  rejected=Counter(v.get("failed") or a.get("reason") or "resolved" for v in rows
                              for a in (v.get("angles") or [{}])))
    print(report)
    store(dest/"report.json",dict(binding=binding,script=code,evidence=h,physical=True,
           known_truth=False,published=False,counters=dict(rx.dec.counts),
           delivery=rates(received,time.perf_counter()-start),report=report))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--physical",type=int,choices=range(1,61))
    opt=p.parse_args()
    if not opt.physical:controls()
    else:run(opt.physical)
