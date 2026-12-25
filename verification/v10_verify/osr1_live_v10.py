"""OSR1 temporary SRAM trial, no image persistence or auto-selection.
Every UDP frame is verified against the grid and cross-checked with C1/D1.
On completion the caller can restore the signed, preceding OSC9 bitstream.
"""
from region_live_v10 import (read_uart,threading,time,socket,sys,Path,sha,ROOT,ARCHIVE,SOURCE,
        need,json,cv2,np,re,argparse,datetime,observe,summarize,save,Record,qualify,burst,
        topology,Parser,port_check,reconcile,show,path,version as base_version,load as predecessor)
from geometry_v10 import row_unpack_v10 as packed
from active_receiver_v10 import image as programmed
def version():
    return dict(region=base_version(),host=sha(Path(__file__)),decoder=packed.version(),
                verifier=sha(Path(__file__).with_name("active_receiver_v10.py")))

def load(bundle):
    r,_=programmed(bundle)
    need(r["pass_internal"] and r["mode"]=="osr1_diagnostic" and r["wire"]=="OSR1" and
         r["epoch"]==89 and not r["metric"] and r["private"] and r["port"]==52010,"qualified OSR1 required")
    d=path(r["run"])
    a=json.loads((d/"osr1.json").read_bytes())
    prev=a["preceding"]
    cfg,blob,m,ancestor,_=predecessor(prev)
    need(a["name"]==r["run"] and prev==r["preceding"] and a["parent"]==ancestor and
         a["grid"]==m and a["wire"]==r["wire"] and cfg.epoch==89 and m["grid"]==r["grid"]
         and r["sources"]==sha(d/"osr1.json") and r["preflight"]==sha(d/"osr1_preflight.json")
         and a["prior"]==sha(ARCHIVE/"timing"/(prev+".json"))
         and a["inputs"]["grid_boot.hex"]==sha(d/"src/grid_boot.hex")==sha(path(ancestor)/"src/grid_boot.hex")
         and Path(r["file"]).resolve().is_relative_to(d) and r["sha"]==sha(Path(r["file"])),
         "unbound board / map or protocol")
    return cfg,blob,m,ancestor,r["sha"],r["run"]

def run(bundle,seconds):
    need(12<=seconds<=300,"12..300 seconds required")
    cfg,grid,m,prior,bit,image=load(bundle)
    port_check()
    cv2.setNumThreads(1)
    rx=packed.PackedInput(cfg,grid,m["grid"],pending=True)
    d=ARCHIVE/("osrtrial_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
    need(d.resolve()==d,"redirected folder")
    d.mkdir()
    print(d.name,flush=True)
    save(d/"profile.json",dict(bundle=bundle,wire="OSR1",image=image,grid_profile=prior,session=d.name,seconds=seconds,
        grid=m["grid"],bit=bit,epoch=cfg.epoch,mode="udp_live",metric=False,files=version()))
    stop,quit_uart,ready=(threading.Event() for _ in range(3))
    packets,problem=[],[]
    parser=Parser()
    bus=threading.Thread(target=read_uart,args=("COM9",quit_uart,ready,packets,parser,problem),daemon=True)
    worker=None
    log=Record(d)
    samples,probes=[],[]
    failed=""
    last=-1.
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sock:
        try:
            if hasattr(socket,"SO_EXCLUSIVEADDRUSE"):sock.setsockopt(socket.SOL_SOCKET,socket.SO_EXCLUSIVEADDRUSE,1)
            sock.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,16<<20)
            sock.settimeout(.045)
            sock.bind(("",SOURCE[1]))
            bus.start()
            need(ready.wait(4) and not problem,"serial reader failed")
            start=time.perf_counter()
            worker=threading.Thread(target=rx.run,args=(sock,stop),daemon=True)
            worker.start()
            while time.perf_counter()-start<seconds:
                if rx.closed:raise RuntimeError(rx.failure or "closed")
                log.collect(rx)
                if not rx.dec.fifo:stop.wait(.002)
                for _ in range(len(rx.dec.fifo)):
                    f=rx.dec.fifo.popleft()
                    need(f["wire"]=="OSR1" and f["decoded_luma"],"decoder path")
                    last=f["seconds"]
                    tick=time.perf_counter()
                    check=topology(f["disp_q"])
                    elapsed=(time.perf_counter()-tick)*1e3
                    samples.append(dict(id=f["frame_id"],tick=f["certificate"]["tick"],wire=f["crc32"],
                                        expected=check,ms=elapsed))
                    if len(samples)%6==1:probes.append(observe(f))
        except Exception as ex:
            failed=repr(ex)
        finally:
            stop.set()
            if worker and worker.ident:worker.join(2)
            end=time.perf_counter()
            if bus.ident:
                quit_uart.wait(.25)
                quit_uart.set()
                bus.join(2)
                if bus.is_alive():problem.append("serial timeout")
            log.close(rx)
            if worker and worker.is_alive():failed="UDP reader did not close"
            if rx.failure:failed=rx.failure
    # Include the tail receipt captured while the reader was draining.
    # A tail without a still-available raster must be recorded as unsampled.
    while rx.dec.fifo:
        f=rx.dec.fifo.popleft()
        if f["seconds"]<=last:continue
        tick=time.perf_counter()
        check=topology(f["disp_q"])
        samples.append(dict(id=f["frame_id"],tick=f["certificate"]["tick"],wire=f["crc32"],
            expected=check,ms=(time.perf_counter()-tick)*1e3))
        last=f["seconds"]
    save(d/"numeric.json",dict(counters=dict(parser.counters),serial=packets,problem=problem,
                                probes=probes,checks=samples))
    save(d/"timing.json",dict(start=locals().get("start",end),end=end,error=failed,
         witnesses=rx.dec.witnesses,counts=dict(rx.dec.counts),validated=rx.dec.validated,baseline=rx.baseline,spool=rx.details(),
         peak=rx.high_water,hashes={k:sha(d/k) for k in ("profile.json","frames.jsonl","numeric.json")}))
    return audit(d.name,True)

def audit(name,initial=False):
    need(re.fullmatch(r"osrtrial_\d{8}_\d{6}_\d{6}",name),"unexpected session")
    d=ARCHIVE/name
    need(d.resolve()==d,"redirected session")
    get=lambda f:json.loads((d/f).read_bytes())
    p,a,t=map(get,("profile.json","numeric.json","timing.json"))
    for key in ("profile.json","numeric.json","frames.jsonl"):
        need(t["hashes"][key]==sha(d/key),"changed receipt")
    cfg,_,m,prior,bit,image=load(p["bundle"])
    need(p["session"]==name and p["image"]==image and p["wire"]=="OSR1" and p["files"]==version() and p["grid"]==m["grid"] and
         p["grid_profile"]==prior and p["bit"]==bit and p["epoch"]==cfg.epoch
         and not p["metric"] and p["mode"]=="udp_live","profile error")
    rows=[json.loads(t) for t in (d/"frames.jsonl").read_bytes().splitlines()]
    need(rows,t["error"] or "no complete frames")
    need(t["witnesses"]==76800*len(rows) and t["validated"]==len(rows)==t["counts"]["complete"] and all(
        v["cfg_epoch"]==cfg.epoch and v["calib_id"]==0 and v["flags"]==13 and v["frac"]==6
        and (v["width"],v["height"])==(640,480) for v in rows),"incorrect wire profile")
    present={(v["frame_id"],v["certificate"]["tick"],v["crc32"]) for v in rows}
    need(all((v["frame"],v["tick"],v["crc"]) in present for v in a["probes"]),"unmatched luma probe")
    q=qualify(rows,t["counts"],t["baseline"],t["end"])
    info=reconcile(rows,a["checks"],a["probes"],a["serial"],a["counters"],cfg.epoch)
    result=dict(session=name,image=p["image"],wire="OSR1",bundle=p["bundle"],witnesses=t["witnesses"],source=sha(d/"timing.json"),error=t["error"],
         issues=q["issues"],metric=False,pass_region=bool(info["clean"] and not a["problem"]
                   and not t["error"] and not info["bad_d1"]),
         transport=q["passed_transport"],serial_error=a["problem"],serial_counts=a["counters"],
         peak=t["peak"],spool=t["spool"],frames=len(rows),wall_fps=len(rows)/(t["end"]-t["start"]),
         submitted=q,region=info,stream=burst(rows) if len(rows)>1 else {},
         photometry=summarize(a["probes"],[])["photometry"])
    if initial:save(d/"summary.json",result)
    need(get("summary.json")==result,"changed report")
    return result

if __name__=="__main__":
    ap=argparse.ArgumentParser()
    group=ap.add_mutually_exclusive_group(required=True)
    group.add_argument("--bundle")
    group.add_argument("--audit")
    ap.add_argument("--seconds",type=int,default=20)
    a=ap.parse_args()
    r=audit(a.audit) if a.audit else run(a.bundle,a.seconds)
    print(r["wire"],"checked right-eye witnesses",r["witnesses"])
    show(r)
    if r["error"]:raise RuntimeError(r["error"])
    if not r["pass_region"] or not r["transport"]:raise SystemExit(2)
