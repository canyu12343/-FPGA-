"""Local-only, bounded acquisition of consented PG200 desk evidence.

Only three fixed slots. This is never a source for the live monitor, a tuning
label or a metric benchmark. Do not persist images elsewhere or duplicate the
eight original rasters into exported archives. Driver is passive and cannot
select any other device.
"""
from optics_wire import (ROOT,sys,time,dump,Path,cv2,np,threading,socket,SOURCE,Profile,
    reliable,BufferedReceiver,identity,W,H,need,json,digest)
from contest_record_v9 import new_run,Session,save_sample,verify_sample
from live_rate import audit
from luma_probe import measure, summary
from udp_contest_v9 import DTYPE
import subprocess
BOX=ROOT/"board_test_kit/results_v10/wired_20261221_1528"
CAMA=BOX/"desk"
SLOTS=("a","b","c")
def check_folder(slot):
    root=CAMA/slot
    need(slot in SLOTS and root.resolve()==root,"unauthorized directory")
    n=0
    if CAMA.exists():
        for x in CAMA.iterdir():
            need(x.name in SLOTS and x.is_dir() and x.resolve()==x,"unexpected slot")
            npairs=len(list(x.glob("*.osc9")))
            need(npairs<=8,"quota")
            n+=npairs
    need(n<=24,"quota")
    return root,n
def memory_gate(frames):
    if len(frames)!=8:return
    a,b=frames[0],frames[-1]
    if any(not all((f["generation"]==a["generation"],(f["frame_id"]-a["frame_id"])&0xffffffff==j,
             f["calib_id"]==0,f["cfg_epoch"]==1,f["flags"]==13,f["frac"]==6,f["width"]==640,f["height"]==480,
             abs(f["certificate"]["skew_lines"])<=1.)) for j,f in enumerate(frames)):return
    if not .20<=b["seconds"]-a["seconds"]<=.32 or not .20<=(b["certificate"]["tick"]-a["certificate"]["tick"])/27000000<=.26:return
    if len({f["crc32"] for f in frames})!=8:return
    def shrink(f,k):return cv2.resize(f[k],(160,120),interpolation=cv2.INTER_AREA)
    motion={}
    for k in ("raw_left","raw_right"):
        base=shrink(a,k)
        changes=np.stack([cv2.absdiff(base,shrink(f,k)) for f in frames[1:]])
        motion[k]=dict(mean_peak=float(changes.mean(axis=(1,2)).max()),
                       frac_over16_peak=float((changes>16).mean(axis=(1,2)).max()))
        if motion[k]["mean_peak"]>4.0 or motion[k]["frac_over16_peak"]>.02:return
    return motion
def record(slot):
    root,n=check_folder(slot)
    need(not root.exists() and n<=16 and BOX.is_dir(),"slot in use or exhausted")
    proc=subprocess.run(["git","check-ignore","-q",str(root/"pair_00000000_0000000000000000.osc9")],cwd=ROOT)
    need(proc.returncode==0,"local data not excluded by git")
    cv2.setNumThreads(1)
    profile=Profile()
    rx=BufferedReceiver(profile)
    stop=threading.Event()
    pick=None
    fail=""
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as s:
        s.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,16<<20)
        s.bind(("",SOURCE[1]))
        d=new_run()
        print(d,flush=True)
        session=Session(d,profile,None,source="udp_headless")
        thread=threading.Thread(target=rx.run,args=(s,stop),daemon=True)
        t=time.perf_counter()
        thread.start()
        try:
            while time.perf_counter()-t<24.:
                if rx.closed:raise RuntimeError(rx.failure or "receiver")
                session.collect(rx)
                now=time.perf_counter()
                gen,frames,_,_=rx.read(now)
                if now-t>1. and frames and 0<=now-frames[-1]["seconds"]<.06:
                    motion=memory_gate(frames)
                    if motion:
                        pick=frames,motion
                        break
                stop.wait(.009)
        except BaseException as e:
            fail=str(e) or type(e).__name__
            raise
        finally:
            stop.set()
            thread.join(2.)
            session.finish(rx,time.perf_counter(),rx.failure or fail or ("thread" if thread.is_alive() else ""))
    session_info=audit(d.name)
    need(pick is not None and not session_info["error"],"no continuous static raster")
    frames,motion=pick
    tags={(f["frame_id"],f["certificate"]["tick"],f["crc32"]) for f in session.rows}
    photos=[]
    for f in frames:
        need((f["frame_id"],f["certificate"]["tick"],f["crc32"]) in tags,"not a live sample")
        photos.append(measure(f))
    root.mkdir(parents=True,exist_ok=False)
    pairs=[]
    for f in frames:
        key=save_sample(root,f)
        m=verify_sample(root/(key+".json"))
        pairs.append(dict(name=key,metadata=digest(root/(key+".json")),payload=m["sha256"]))
    rec=dict(slot=slot,driver=digest(Path(__file__)),session=d.name,support=session_info["inputs"],
             raw=pairs,motion=motion,stats=summary(photos),observation=photos,
             private=True,desk_only=True,calibrated=False,physical_accuracy_verified=False)
    with (root/"manifest.json").open("x",encoding="utf8") as z:z.write(dump(rec)+"\n")
    verify(slot)
def verify(slot):
    root,n=check_folder(slot)
    m=json.loads((root/"manifest.json").read_bytes())
    need(m["private"] and m["desk_only"] and not m["calibrated"] and m["slot"]==slot and
         m["support"]==audit(m["session"])["inputs"] and len(m["raw"])==len(set(t["name"] for t in m["raw"]))==8,"identity")
    need({x.name for x in root.iterdir()}=={"manifest.json"}|{t["name"]+suffix for t in m["raw"]
          for suffix in (".json",".osc9")},"unexpected file")
    for rec in m["raw"]:
        p=root/(rec["name"]+".json")
        need(p.resolve().parent==root and digest(p)==rec["metadata"] and verify_sample(p)["sha256"]==rec["payload"],"sample")
    print("private",slot,n,"/24",m["session"],m["stats"],flush=True)
    return m
def frames(slot):
    root,_=check_folder(slot)
    m=verify(slot)
    for rec in m["raw"]:
        p=root/(rec["name"]+".json")
        f=verify_sample(p)
        raw=p.with_suffix(".osc9").read_bytes()
        need(digest(p)==rec["metadata"] and f["sha256"]==rec["payload"],"changed")
        a=np.frombuffer(raw,DTYPE).reshape(H,W)
        yield dict(f,raw=raw,**{k:a[k] for k in DTYPE.names})
if __name__=="__main__":
    need(len(sys.argv)==3 and sys.argv[1] in ("check","capture") and sys.argv[2] in SLOTS,"use check or capture, slot a/b/c")
    (verify if sys.argv[1]=="check" else record)(sys.argv[2])

