"""Inspect unaltered camera luma, received disparity and confidence on the physical cable.
Records scalars only. No correspondence search, no frame synthesis and no metric output.
"""
from optics_wire import (ROOT,sys,time,dump,Path,cv2,np,threading,socket,SOURCE,Profile,
    reliable,BufferedReceiver,identity,W,H,need,json,digest)
from contest_record_v9 import new_run,Session
from live_rate import audit
import statistics
def pct(mask):return round(100.*float(np.mean(mask)),4)
def levels(a):
    v=cv2.calcHist([a],[0],None,[256],[0,256]).ravel().cumsum()
    q=np.searchsorted(v,np.array([.01,.10,.5,.9,.99])*a.size).tolist()
    return dict(q=q,mean=round(float(a.mean()),4),dark16=pct(a<16),zero=pct(a==0),bright245=pct(a>=245),
                textured=pct(cv2.absdiff(a,cv2.GaussianBlur(a,(7,7),1.6))>4))
def measure(f):
    need(f["calib_id"]==0 and f["cfg_epoch"]==1 and f["flags"]==13 and f["frac"]==6,"diagnostic mode")
    a,b,q,c=[np.ascontiguousarray(f[k]) for k in ("raw_left","raw_right","disp_q","conf")]
    valid=reliable(q,c)
    need(all(not identity(raw,f[k]) for raw,k in [(a,"left"),(b,"right")]),"bad remap identity")
    need(int(valid.sum())==W*H-f["certificate"]["excluded"],"count mismatch")
    return dict(frame=f["frame_id"],tick=f["certificate"]["tick"],crc=f["crc32"],left=levels(a),right=levels(b),
               reliable=pct(valid),zncc=pct((c&128)!=0),high_of_reliable=pct(q[valid]>=64*70) if valid.any() else None,
               dline=f["dline"],cycle=f["certificate"]["dt_cyc"],loc_error=f["certificate"]["loc_error"])
def summary(rows):
    if not rows:return dict(n=0)
    def med(s):return round(float(statistics.median(s)),4)
    out=dict(n=len(rows),cc_errors=sum(r["loc_error"] for r in rows))
    for k in ["left","right"]:
        out[k]={a:med(r[k][a] for r in rows) for a in ("mean","dark16","zero","bright245","textured")}
        out[k]["q"]=[med(r[k]["q"][i] for r in rows) for i in range(5)]
    for k in ("reliable","zncc","high_of_reliable","cycle"):
        x=[r[k] for r in rows if r[k] is not None]
        if x:out[k]=med(x)
    return out
def run(dest,duration):
    need(dest.parent.parent==ROOT/"board_test_kit/results_v10" and dest.parent.name.startswith("wired_")
         and 3<=duration<=120,"path and time")
    dest.mkdir()
    cv2.setNumThreads(1)
    p=Profile()
    rx=BufferedReceiver(p)
    rows=[]
    stop=threading.Event()
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as s:
        s.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,16<<20)
        s.bind(("",SOURCE[1]))
        d=new_run()
        session=Session(d,p,None,source="udp_headless")
        print(d,flush=True)
        th=threading.Thread(target=rx.run,args=(s,stop),daemon=True)
        th.start()
        t0=limit=time.perf_counter()
        last=None
        failure=""
        try:
            while time.perf_counter()-t0<duration:
                if rx.closed:raise RuntimeError(rx.failure or "receiver stopped")
                session.collect(rx)
                now=time.perf_counter()
                _,frames,_,_=rx.read(now)
                if frames and now>=limit and frames[-1]["seconds"]!=last and 0<=now-frames[-1]["seconds"]<.3:
                    last=frames[-1]["seconds"]
                    limit=now+.15
                    rows.append(measure(frames[-1]))
                    if len(rows)%15==1:print(summary(rows[-15:]),flush=True)
                stop.wait(.008)
        except BaseException as e:
            failure=str(e) or type(e).__name__
            raise
        finally:
            stop.set()
            th.join(2.)
            session.finish(rx,time.perf_counter(),rx.failure or failure or ("thread" if th.is_alive() else ""))
    evidence=audit(d.name)
    support={(i["frame_id"],i["certificate"]["tick"],i["crc32"]) for i in session.rows}
    need(rows and all((v["frame"],v["tick"],v["crc"]) in support for v in rows),"no confirmed samples")
    stats=summary(rows)
    with (dest/"summary.json").open("x",encoding="utf8") as f:
        f.write(dump(dict(session=d.name,stats=stats,observations=rows,metric=False,
            driver=digest(Path(__file__)),receipt=evidence["inputs"]))+"\n")
    print(stats,flush=True)
if __name__=="__main__":run(Path(sys.argv[1]).resolve(),int(sys.argv[2]))

