"""Observe OSC9 row misregistration over a live interval. Never save pixels.

All features are temporary. Numeric camera-model residuals only. The first
half proposes a bounded vertical model. The second half only scores it.
Nothing here sends coefficients to the FPGA or reports a size or range.
"""
from meter_compare import (ROOT,sys,time,dump,Path,cv2,np,threading,socket,SOURCE,Profile,
                         need,json,digest,audit,LocalReceiver,signature,new_run,Session,folder)
from geometry_v10 import vertical_fit as reg
from geometry_v10.stream_dashboard import signed_support
from udp_contest_v9 import reliable
import statistics
from collections import Counter
from contextlib import closing

def measure(f,fixed):
    need(f["calib_id"]==0 and f["cfg_epoch"]==1 and f["flags"]==13 and f["frac"]==6,"identity only")
    r=dict(frame=f["frame_id"],tick=f["certificate"]["tick"],crc=f["crc32"])
    pts=reg.candidates(f["raw_left"],f["raw_right"])
    if pts is None:return dict(r,usable=False,fit_allowed=False,reason=reg.FAIL)
    left,right=pts
    fit=reg.fit(left,right)
    r.update(fit)
    if fixed is not None:
        b,v,_,_=reg.system(left,right)
        r["residual_px"]=reg.stats(abs(v-b@fixed))
        r["wrong_sign_px"]=reg.stats(abs(v+b@fixed))
    x,y=np.rint(left).astype(int).T
    q,c=f["disp_q"],f["conf"]
    err=np.abs(q[y,x]/64.-(left[:,0]-right[:,0]))
    v=reliable(q,c)
    for k,m in (("reliable",v),("refined",v&(c>=128)),("overlay",signed_support(q,c))):
        s=m[y,x]
        if s.sum()>=5:
            r[k]=dict(n=int(s.sum()),abs_px=reg.stats(err[s]),under2=float(np.mean(err[s]<2.)))
    return r

def freeze(rows):
    # Count failures in the denominator. A static experiment never justifies
    # applying an optical model to a different range, pose or camera profile.
    good=[r["coefficients"] for r in rows if r["fit_allowed"]]
    if len(good)<5 or len(good)<.8*len(rows):return None
    b=np.median(good,axis=0)
    if np.max(abs((good-b)@reg.CORNERS.T))>.5:return None
    return b

def describe(rows):
    ok=[r for r in rows if r["usable"]]
    r=dict(n=len(rows),usable=len(ok),accepted=sum(t["fit_allowed"] for t in rows),
           reasons=dict(Counter(t["reason"] for t in rows)))
    for field in ("points","cells","dy","raw_abs","held_abs","corner_disagreement","residual_px","wrong_sign_px"):
        vals=[t[field] for t in rows if field in t]
        if vals:r[field]=np.median(vals,axis=0).tolist()
    for label in ("reliable","refined","overlay"):
        u=[t[label] for t in rows if label in t]
        if u:r[label]={k:np.median([v[k] for v in u],axis=0).tolist() for k in u[0]}
    return r

def run(name,duration):
    need(15<=duration<=60,"bounded test")
    dest=folder(name)
    dest.mkdir()
    cv2.setNumThreads(1)
    profile=Profile()
    rx=LocalReceiver(profile)
    stop=threading.Event()
    first=[]
    later=[]
    model=None
    problem=""
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as s:
        s.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,16<<20)
        s.settimeout(.045)
        d=new_run()
        log=Session(d,profile,None,source="udp_headless")
        s.bind(("",SOURCE[1]))
        worker=threading.Thread(target=rx.run,args=(s,stop),daemon=True)
        start=deadline=time.perf_counter()
        worker.start()
        last=None
        print(d.name,flush=True)
        try:
            while time.perf_counter()-start<duration:
                if rx.closed:raise RuntimeError(rx.failure or "reader stopped")
                log.collect(rx)
                now=time.perf_counter()
                _,frames,_,_=rx.read(now)
                if frames and now>=deadline and 0<=now-frames[-1]["seconds"]<.10 and frames[-1]["seconds"]!=last:
                    last=frames[-1]["seconds"]
                    deadline=now+.60
                    if now-start<duration/2:
                        first.append(measure(frames[-1],None))
                    else:
                        if not later:
                            model=freeze(first)
                            print("first",describe(first),"stable",model is not None,flush=True)
                        later.append(measure(frames[-1],model))
                stop.wait(.01)
        except BaseException as exc:
            problem=str(exc) or type(exc).__name__
            raise
        finally:
            stop.set()
            worker.join(2.)
            log.finish(rx,time.perf_counter(),rx.failure or problem or ("thread" if worker.is_alive() else ""))
    info=audit(d.name)
    ids={(t["frame_id"],t["certificate"]["tick"],t["crc32"]) for t in log.rows}
    need(first and later and all((r["frame"],r["tick"],r["crc"]) in ids for r in first+later),"not live")
    result=dict(session=d.name,first=describe(first),second=describe(later),
                fixed=model.tolist() if model is not None else None,
                first_records=first,second_records=later,receipt=info["inputs"],reader=signature(),
                controller=digest(Path(__file__)),solver=digest(Path(reg.__file__)),
                raster_saved=False,metric=False,applied=False)
    with (dest/"summary.json").open("x",encoding="utf8") as f:f.write(dump(result)+"\n")
    print("second",result["second"],flush=True)

if __name__=="__main__":
    need(len(sys.argv)==3,"label and seconds")
    run(sys.argv[1],int(sys.argv[2]))
