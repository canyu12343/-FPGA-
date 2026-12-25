"""Within-frame on-wire A/B test. Persist only counts, times and hashed profile.

The independent sparse displacement diagnostic cannot change a Q6 value, the
selection rule or any camera parameters. There is no image sink or RPC.
"""
from row_station import (ROOT,ARCHIVE,profile,row_input,threading,socket,time,sys,
       Path,json,sha,reg,np,cv2,SOURCE,need,datetime,sources,save,qualify,burst)
from active_receiver_v10 import current
from geometry_v10 import q6_regions as policy
from geometry_v10.stream_dashboard import signed_support
from udp_contest_v9 import reliable
from statistics import median
LOCK="cell_lock_20261221_195520_060049.json"
LOCK_HASH="dd9438141927d5e13466843063e218a0270def12064dd68dd38b44fc9749aac7"
CERT="cell_check_20261221_195529_153864.json"
CERT_HASH="0af183ab61bf154f381c4b83b90e67e720be2a4372bdb470ddf544170865fc73"

def verified_policy():
    load=lambda name:json.loads((ARCHIVE/name).read_bytes())
    need(sha(ARCHIVE/LOCK)==LOCK_HASH and sha(ARCHIVE/CERT)==CERT_HASH,"wrong preview approval records")
    a,b=load(LOCK),load(CERT)
    need(a["frozen"]==policy.version() and a["decision"]=="pair" and not a["physical"] and
         b["lock"]==LOCK and b["digest"]==LOCK_HASH and b["passed"] and all(b["tests"].values())
         and all(sha(Path(__file__).with_name(f))==h for f,h in a["files"].items()),"unverified preview")
    policy.loaded()
    return dict(source=sha(Path(__file__)),lock=LOCK_HASH,check=CERT_HASH,implementation=a["frozen"])

def test_frame(f,run_optics,prev):
    l,r,q,c=(np.ascontiguousarray(f[k]) for k in ("left","right","disp_q","conf"))
    old=signed_support(q,c)
    start=time.perf_counter_ns()
    use=policy.select(policy.observe(l,r,q,c))
    elapsed=(time.perf_counter_ns()-start)/1.e6
    masks={"trusted":reliable(q,c),"previous":old,"candidate":use}
    need(not np.any(use&~masks["trusted"]),"invalid q")
    result=dict(frame=f["frame_id"],tick=f["certificate"]["tick"],crc=f["crc32"],ms=elapsed,
          cc_err=bool(f["certificate"]["loc_error"]),mean=[float(l.mean()),float(r.mean())])
    matched=None
    if run_optics:
        data=reg.candidates(f["raw_left"],f["raw_right"])
        if data is not None:
            a,b=data
            x,y=np.rint(a).astype(int).T
            e=np.abs(q[y,x]/64.-(a[:,0]-b[:,0]))
            matched=dict(total=len(e))
            for k,v in masks.items():
                err=e[v[y,x]]
                matched[k]=dict(n=len(err),under2=int((err<2.).sum()),under1=int((err<1.).sum()))
        result["matched"]=matched or {}
    result["policies"]={}
    consecutive=prev and ((f["frame_id"]-prev[0])&0xffffffff)==1
    if consecutive:delta=cv2.absdiff(q,prev[1])>128
    for key,m in masks.items():
        z=dict(n=int(m.sum()),high=int((m&(q>=64*70)).sum()))
        if consecutive:
            both=prev[2][key]&m
            z.update(changed=int((prev[2][key]^m).sum()),both=int(both.sum()),jump=int((delta&both).sum()))
        result["policies"][key]=z
    return result,(f["frame_id"],q,masks)

def report(frames):
    pct=lambda n,d:round(float(n)*100/d,5) if d else None
    area=640*480
    a=[x["matched"] for x in frames if x.get("matched")]
    r={"n":len(frames),"cc_errors":sum(int(t["cc_err"]) for t in frames),
       "optics":len(a),"features":sum(t["total"] for t in a),
       "msec":np.percentile([x["ms"] for x in frames],[50,90,99]).tolist(),
       "mean":np.median([t["mean"] for t in frames],axis=0).tolist()}
    for key in ("trusted","previous","candidate"):
        v=[t["policies"][key] for t in frames]
        n=sum(t["n"] for t in v)
        b=[t for t in v if "changed" in t]
        total=sum(t[key]["n"] for t in a)
        ok2=sum(t[key]["under2"] for t in a)
        r[key]=dict(cover=pct(n,len(v)*area),hi=pct(sum(t["high"] for t in v),n),
            changes=pct(sum(t["changed"] for t in b),area*len(b)),
            consecutive=len(b),jumps=pct(sum(t["jump"] for t in b),sum(t["both"] for t in b)),
            probes=total,keep=pct(total,r["features"]),ok1=pct(sum(t[key]["under1"] for t in a),total),
            ok2=pct(ok2,total),net2=pct(ok2,r["features"]))
    return r

def run(seconds):
    need(8<=seconds<=75,"duration")
    verify=verified_policy()
    p=current()
    cfg,grid,m=profile(p["run"])
    rx=row_input.RowInput(cfg,grid,m["grid"])
    cv2.setNumThreads(1)
    stop=threading.Event()
    now=time.perf_counter
    frames=[]; index=[]
    prev=None
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sock:
        sock.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,16<<20)
        sock.settimeout(.045)
        sock.bind(("",SOURCE[1]))
        start=now(); poll=start+.1
        t=threading.Thread(target=rx.run,args=(sock,stop),daemon=True)
        t.start()
        try:
            while now()-start<seconds:
                need(not rx.closed,rx.failure or "reader closed")
                index.extend(rx.drain()[0])
                _,batch,_,_=rx.read(now())
                if not batch or (prev and batch[-1]["frame_id"]==prev[0]):
                    stop.wait(.002);continue
                f=batch[-1]
                if not 0<=now()-f["seconds"]<.100:stop.wait(.002);continue
                sample=now()>=poll
                if sample:poll=now()+.85
                a,prev=test_frame(f,sample,prev)
                frames.append(a)
        finally:
            stop.set()
            t.join(2)
            end=now()
            index.extend(rx.drain()[0])
    need(not t.is_alive() and not rx.failure and frames and
        len(index)==rx.dec.validated and current()==p and verify==verified_policy(),"incomplete run")
    keys={(x["frame_id"],x["certificate"]["tick"],x["crc32"]) for x in index}
    need(len(keys)==len(index) and all((x["frame"],x["tick"],x["crc"]) in keys for x in frames),"unknown frame")
    summary=report(frames)
    receipt=ARCHIVE/("optics_live_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f")+".json")
    issues=qualify(index,rx.dec.counts,rx.baseline,end)["issues"]
    info=dict(total=len(index),absent=burst(index)["absent_ids"],issues=issues,
              fps=len(index)/(end-start),summary=summary)
    save(receipt,dict(info,observations=frames,seconds=end-start,
          policy=verify,profile=p,reader=sources(),physical=True,metric=False))
    print(receipt.name,info)
if __name__=="__main__":run(int(sys.argv[1]))
