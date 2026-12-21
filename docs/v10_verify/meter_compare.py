"""Join real A54D records to canonical, CRC-checked OSC9 frames by ID.

The live check stores scalar counts only. It cannot request exposure changes,
save a picture or claim that the cameras are calibrated. A stored desk slot
can be checked separately with an overlapping, passive COM record.
"""
from optics_wire import (ROOT,sys,time,dump,Path,cv2,np,threading,socket,SOURCE,Profile,
                         need,json,digest,audit)
from geometry_v10.input_v10 import LocalReceiver,signature
from luma_probe import measure,summary
from contest_record_v9 import new_run,Session
from geometry_v10 import camera_status as serial
from desk_session import BOX,CAMA,frames
from collections import Counter
import re

def folder(n):
    need(re.fullmatch(r"[a-z][a-z_0-9]+",n) and (BOX/n).resolve()==BOX/n,"unsafe path")
    return BOX/n

def derived(f):
    r=measure(f)
    for eye,k in (("raw_left","l"),("raw_right","r")):
        v=f[eye][48:432,64:576]
        need(v.shape==(384,512),"raw area")
        r["mean_"+k]=int(v.sum())>>10
        r["clip_"+k]=int(np.count_nonzero(v>=248))>>10
    q=f["disp_q"]
    r["fg"]=int(np.count_nonzero((q>=64)&(q<=6080)))
    return r

def run(n,duration):
    need(3<=duration<=120,"interval")
    dest=folder(n)
    dest.mkdir()
    cv2.setNumThreads(1)
    cfg=Profile()
    receiver=LocalReceiver(cfg)
    stop=threading.Event()
    rows=[]
    error=""
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as s:
        s.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,16<<20)
        s.settimeout(.045)
        s.bind(("",SOURCE[1]))
        d=new_run()
        log=Session(d,cfg,None,source="udp_headless")
        print(d,flush=True)
        worker=threading.Thread(target=receiver.run,args=(s,stop),daemon=True)
        worker.start()
        start=deadline=time.perf_counter()
        last=-1
        try:
            while time.perf_counter()-start<duration:
                if receiver.closed:raise RuntimeError(receiver.failure or "closed")
                log.collect(receiver)
                now=time.perf_counter()
                _,batch,_,_=receiver.read(now)
                if batch and now>=deadline and batch[-1]["seconds"]!=last and 0<=now-batch[-1]["seconds"]<.10:
                    last=batch[-1]["seconds"]
                    deadline=now+.14
                    rows.append(derived(batch[-1]))
                stop.wait(.006)
        except BaseException as exc:
            error=str(exc) or type(exc).__name__
            raise
        finally:
            stop.set()
            worker.join(2)
            log.finish(receiver,time.perf_counter(),receiver.failure or error or ("thread" if worker.is_alive() else ""))
    info=audit(d.name)
    support={(v["frame_id"],v["certificate"]["tick"],v["crc32"]) for v in log.rows}
    need(rows and all((v["frame"],v["tick"],v["crc"]) in support for v in rows),"no confirmed frame")
    stats=summary(rows)
    with (dest/"summary.json").open("x",encoding="utf8") as f:
        f.write(dump(dict(session=d.name,stats=stats,observations=rows,metric=False,
                         driver=digest(Path(__file__)),receipt=info["inputs"],
                         reader=signature(),spool=receiver.details()))+"\n")
    print(stats,flush=True)

def compare(photo,port):
    p=folder(port)
    raw=(p/"capture.bin").read_bytes()
    records,rep=serial.parse(raw)
    logged=json.loads((p/"summary.json").read_bytes())
    need(rep["sha256"]==logged["sha256"] and
         logged["parser_sha256"]==digest(Path(serial.__file__)) and
         all(logged[k]==v for k,v in rep.items()),"serial archive does not reproduce")
    pairs=[u for u in records if u["kind"]=="commit"]
    by_id={u["pair"]:u for u in pairs}
    need(len(by_id)==len(pairs)>0 and not rep["committed_gaps"].get("reset_or_reorder"),"commit ambiguity")
    slot=photo in ("a","b","c")
    if slot:
        rows=[derived(f) for f in frames(photo)]
        source=CAMA/photo/"manifest.json"
    else:
        source=folder(photo)/"summary.json"
        rec=json.loads(source.read_bytes())
        rows=rec["observations"]
        need(rec["driver"]==digest(Path(__file__)) and rec["reader"]==signature() and
             rec["receipt"]==audit(rec["session"])["inputs"] and
             rec["stats"]==summary(rows),"stale optical evidence")
    joined=[]
    errors=Counter()
    for row in rows:
        u=by_id.get(row["frame"])
        if u is None:
            errors["missing"]+=1
            continue
        for k in ("l","r"):
            if row["mean_"+k]!=round(192*u["y_"+k]):errors["mean_"+k]+=1
            if row["clip_"+k]!=round(192*u["saturated_"+k]):errors["clip_"+k]+=1
        if row["fg"]!=u["fg_pixels"]:errors["fg"]+=1
        if bool(row["loc_error"])!=bool(u["loc_errors"]):errors["ccl"]+=1
        if not u["decision"]&128:errors["support"]+=1
        joined.append(u)
    faults=rep["counters"]
    ok=not errors and len(joined)>=(8 if slot else 15) and not (
        faults.get("malformed",0) or faults.get("crc_error",0))
    result=dict(n=len(rows),checked=len(joined),issues=dict(errors),
          flags=dict(Counter(u["loc_errors"] for u in joined)),private=True,passed=ok,
          source=digest(source),serial=rep["sha256"],controller=digest(Path(__file__)),
          observations=summary(rows),field_verified=False)
    target=p/("joined_"+photo+".json")
    data=dump(result)+"\n"
    if not target.exists():
        with target.open("x",encoding="utf8") as f:f.write(data)
    need(target.read_text(encoding="utf8")==data,"changed join")
    print(result)
    need(ok,"camera and commit disagreement")

if __name__=="__main__":
    need(len(sys.argv)==4 and sys.argv[1] in ("sample","compare"),"sample NAME SECS or compare SLOT_OR_NAME SERIAL")
    if sys.argv[1]=="sample":run(sys.argv[2],int(sys.argv[3]))
    else:compare(*sys.argv[2:])
