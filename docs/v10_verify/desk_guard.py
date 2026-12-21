"""Private desk-only gating for slots b and c. No automatic retries or exports.

Use an already-authorized local desk observation to veto a changed viewpoint.
Only aggregate scores are reported. A failure to establish the same view
stops before the mandatory fixed-slot allocation and before any image write.
"""
from desk_session import (check_folder,frames,memory_gate,ROOT,BOX,CAMA,need,np,cv2,Profile,
        threading,socket,SOURCE,new_run,Session,time,audit,save_sample,verify_sample,
        digest,measure,summary,verify,dump,Path,sys,subprocess)
from geometry_v10.input_v10 import LocalReceiver,signature
import contextlib,io

def shrink(group,eye):
    grey=np.mean([cv2.resize(f[eye],(160,120),interpolation=cv2.INTER_AREA) for f in group],
                 axis=0,dtype=np.float32)
    return cv2.GaussianBlur(grey,(5,5),.9)

def ranks(m):
    _,inv,n=np.unique(m.ravel(),return_counts=True,return_inverse=True)
    return ((np.cumsum(n)-n*.5)[inv].reshape(m.shape)/m.size).astype("f")

def texture(v):
    return cv2.magnitude(cv2.Sobel(v,-1,1,0),cv2.Sobel(v,-1,0,1))

def compare(a,b):
    ar,br=ranks(a),ranks(b)
    def rho(x,y):
        return float(cv2.matchTemplate(x,y,cv2.TM_CCOEFF_NORMED)[0,0]) if x.std()>.005 and y.std()>.005 else 0.
    def match(u,v):
        gu,gv=texture(u),texture(v)
        x=gu>=np.quantile(gu,.96)
        y=gv>=np.quantile(gv,.92)
        return float(np.mean(cv2.dilate(y.astype("u1"),np.ones((5,5),"u1"))[x])) if x.any() else 0.
    def sections(c):return c.reshape(3,40,4,40).swapaxes(1,2).reshape(12,40,40)
    zones=[rho(v,w) for v,w in zip(sections(ar),sections(br))]
    return dict(rank_correlation=round(rho(ar,br),4),zones=sum(v>.45 for v in zones),
                edge_recall=round(match(a,b),4),edge_precision=round(match(b,a),4))

def agree(v):
    return (v["rank_correlation"]>=.80 and v["zones"]>=8 and v["edge_recall"]>=.70 and
            v["edge_precision"]>=.65)

EYES=("raw_left","raw_right")
def acquire(slot,save):
    root,n=check_folder(slot)
    need(slot in ("b","c") and not root.exists() and n==(8 if slot=="b" else 16),"fixed local slots")
    need(subprocess.run(["git","check-ignore","-q",str(root/"private.osc9")],cwd=ROOT).returncode==0,
         "git exclusion required")
    cv2.setNumThreads(1)
    # A is the sole scene reference, irrespective of which slot is free.
    with contextlib.redirect_stdout(io.StringIO()):
        group=list(frames("a"))
    refs={eye:shrink(group,eye) for eye in EYES}
    del group
    meta=Profile()
    rx=LocalReceiver(meta)
    stop=threading.Event()
    sample=None
    failure=""
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as s:
        s.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,16<<20)
        s.settimeout(.045)
        s.bind(("",SOURCE[1]))
        d=new_run()
        log=Session(d,meta,None,source="udp_headless")
        t=time.perf_counter()
        th=threading.Thread(target=rx.run,args=(s,stop),daemon=True)
        th.start()
        try:
            while time.perf_counter()-t<8:
                if rx.closed:raise RuntimeError(rx.failure or "receiver closed")
                log.collect(rx)
                now=time.perf_counter()
                _,batch,_,_=rx.read(now)
                if now>t+1 and batch and 0<=now-batch[-1]["seconds"]<.06:
                    motion=memory_gate(batch)
                    if motion:
                        sample=list(batch),motion
                        break
                stop.wait(.012)
        except BaseException as e:
            failure=str(e) or type(e).__name__
            raise
        finally:
            stop.set()
            th.join(2)
            log.finish(rx,time.perf_counter(),rx.failure or failure or ("thread" if th.is_alive() else ""))
    info=audit(d.name)
    need(sample is not None and not info["error"] and rx.epochs==0,"no continuous static raster")
    batch,motion=sample
    result={k:compare(refs[k],shrink(batch,k)) for k in EYES}
    same=all(agree(v) for v in result.values())
    print("view consistent",same,result,flush=True)
    if not same or not save:
        print("no images written")
        return
    tags={(r["frame_id"],r["certificate"]["tick"],r["crc32"]) for r in log.rows}
    need(len(batch)==8 and all((r["frame_id"],r["certificate"]["tick"],r["crc32"]) in tags
         for r in batch),"raster identity")
    photos=[measure(f) for f in batch]
    need(check_folder(slot)==(root,n),"another writer")
    root.mkdir(exist_ok=False)
    pairs=[]
    for f in batch:
        key=save_sample(root,f)
        m=verify_sample(root/(key+".json"))
        pairs.append(dict(name=key,metadata=digest(root/(key+".json")),payload=m["sha256"]))
    obj=dict(slot=slot,driver=digest(Path(__file__)),session=d.name,support=info["inputs"],
             raw=pairs,motion=motion,stats=summary(photos),observation=photos,view_check=result,
             reader=signature(),private=True,desk_only=True,calibrated=False,physical_accuracy_verified=False)
    with (root/"manifest.json").open("x",encoding="utf8") as f:f.write(dump(obj)+"\n")
    verify(slot)

if __name__=="__main__":
    need(len(sys.argv)==3 and sys.argv[1] in ("compare","store"),"compare or store b/c")
    acquire(sys.argv[2],sys.argv[1]=="store")
