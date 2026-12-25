"""Co-verify a nonmetric OSC9 VGA receiver and C1/D1 witnesses on the same frames.

The image key must point to a qualified component_diagnostic build. This
receiver never invokes the programmer, saves camera pixels or writes to COM9.
"""
from row_station import (read_uart,compare,serial,threading,time,socket,sys,Path,sha,
        ROOT,ARCHIVE,SOURCE,dump,need,json,cv2,np,re,argparse,Counter,datetime,
        profile,observe,summarize,save,Record,row_input,qualify,burst,sources)
from camera_board import path
from geometry_v10.region_oracle import topology
from geometry_v10.region_status import Parser
import subprocess,statistics

FIELDS=("fg","components","largest","crc","hits")

def version():
    root=ROOT/"software/host_pc/geometry_v10"
    return dict(reader=sources(),entry=sha(Path(__file__)),oracle=sha(root/"region_oracle.py"),
                parser=sha(root/"region_status.py"))

def load(image):
    d=path(image)
    r=json.loads((d/"component.json").read_bytes())
    cert=json.loads((ARCHIVE/"timing"/(image+".json")).read_bytes())
    cfg,blob,m=profile(r["parent"])
    bit=Path(cert["file"])
    need(r["name"]==cert["run"]==image and cert["pass_internal"] and cert["private"] and
         cert["mode"]==r["profile"]=="component_diagnostic" and not cert["metric"] and
         cert["sources"]==sha(d/"component.json") and cert["preflight"]==sha(d/"component_preflight.json")
         and cert["port"]==52010 and bit.resolve().is_relative_to(d) and sha(bit)==cert["sha"] and
         r["parent_manifest"]==sha(path(r["parent"])/"row.json") and
         r["grid"]==m and m["grid"]==cert["grid"] and m["epoch"]==cert["epoch"] and
         r["inputs"]["grid_boot.hex"]==sha(path(r["parent"])/"src/grid_boot.hex")==
         sha(d/"src/grid_boot.hex"),"wrong hardware profile")
    return cfg,blob,m,r["parent"],cert["sha"]

def stats(x):
    if not x:return None
    return dict(lo=min(x),p50=statistics.median(x),p95=sorted(x)[(len(x)*95-1)//100],hi=max(x))

def reconcile(rows,samples,probes,items,counters,e):
    errors=Counter()
    optical=compare(probes,items,counters)
    if not optical["confirmed"]:errors["exposure"]+=1
    c1=[v for v in items if v["kind"]=="commit"]
    d1=[v for v in items if v["kind"]=="regions"]
    c={v["pair"]:v for v in c1}
    d={v["pair"]:v for v in d1}
    if len(d1)!=len(d) or len(c1)!=len(c):errors["duplicate"]+=1
    if counters.get("crc_error") or counters.get("malformed"):errors["serial_decode"]+=1
    for label,records in [("c1",c1),("d1",d1)]:
        jumps=serial.gaps(records)
        if jumps.get("reset_or_reorder"):errors[label+"_reorder"]+=1
    fresh={r["frame_id"]:r for r in rows}
    sampled={v["id"]:v for v in samples}
    if len(sampled)!=len(samples) or len(fresh)!=len(rows):errors["duplicate_frame"]+=1
    need(set(sampled)<=set(fresh),"orphan component observation")
    confirmed=0
    for key,x in sampled.items():
        f=fresh[key]
        cert=f["certificate"]
        need((x["tick"],x["wire"])==(cert["tick"],f["crc32"]),"orphan id")
        if not cert["loc_ok"] or cert["loc_error"] or cert["found"]:errors["udp_locator"]+=1
        expected=x["expected"]
        u=c.get(key)
        v=d.get(key)
        if not (u and v):
            errors["missing_c1" if not u else "missing_d1"]+=1
            continue
        if u["loc_errors"] or u["fg_pixels"]!=expected["fg"] or not u["verified"] or not u["vts_lock"]:
            errors["c1_inconsistent"]+=1
            continue
        if not v["ok"] or v["epoch"]!=e:
            errors["d1_fault"]+=1
            continue
        mismatch=[n for n in FIELDS if v[n]!=expected[n]]
        if mismatch:errors.update(mismatch)
        else:confirmed+=1
    if len(samples)!=len(rows):errors["unsampled"]+=len(rows)-len(samples)
    if len(samples)<120:errors["too_short"]+=1
    return dict(clean=not errors,checked=len(samples),matched=confirmed,issues=dict(errors),optical=optical,
                c1=len(c1),d1=len(d1),c1_gaps=serial.gaps(c1),d1_gaps=serial.gaps(d1),
                bad_d1=sum(not v["ok"] for v in d1),rollover=sum(v["overrun"] for v in d1),
                pop=stats([v["fg"] for v in d1]),components=stats([v["components"] for v in d1]),
                largest=stats([v["largest"] for v in d1]),time_ms=stats([v["ms"] for v in samples]))

def port_check():
    cmd=r"""$a=@(Get-CimInstance Win32_SerialPort -Filter "DeviceID='COM9'" |
      Where-Object {$_.PNPDeviceID -match '^USB\\VID_10C4&PID_EA60\\'})
    if($a.Count -ne 1){exit 1}"""
    p=subprocess.run(["pwsh.exe","-NoProfile","-NonInteractive","-Command",cmd],
                     capture_output=True,timeout=45,creationflags=0x08000000)
    need(p.returncode==0,"missing PG200 COM9")

class Pending(row_input.RowDecoder):
    # Only from the live stream. The native receiver clears its display ring
    # on close. Preserve the last validated frames in RAM just long enough
    # to check the final statistics, including the in-flight final packet.
    def __init__(self,*args):
        from collections import deque
        super().__init__(*args)
        self.fifo=deque(maxlen=3)
    def push(self,*args,**kwargs):
        v=super().push(*args,**kwargs)
        if v is not None:self.fifo.append(v)
        return v

def run(image,seconds):
    need(12<=seconds<=300,"12..300 seconds required")
    cfg,grid,m,prior,bit=load(image)
    port_check()
    cv2.setNumThreads(1)
    rx=row_input.RowInput(cfg,grid,m["grid"])
    rx.dec=Pending(cfg,grid,m["grid"])
    d=ARCHIVE/("regions_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
    need(d.resolve()==d,"redirected folder")
    d.mkdir()
    print(d.name,flush=True)
    save(d/"profile.json",dict(image=image,grid_profile=prior,session=d.name,seconds=seconds,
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
         counts=dict(rx.dec.counts),validated=rx.dec.validated,baseline=rx.baseline,spool=rx.details(),
         peak=rx.high_water,hashes={k:sha(d/k) for k in ("profile.json","frames.jsonl","numeric.json")}))
    return audit(d.name,True)

def audit(name,initial=False):
    need(re.fullmatch(r"regions_\d{8}_\d{6}_\d{6}",name),"unexpected session")
    d=ARCHIVE/name
    need(d.resolve()==d,"redirected session")
    get=lambda f:json.loads((d/f).read_bytes())
    p,a,t=map(get,("profile.json","numeric.json","timing.json"))
    for key in ("profile.json","numeric.json","frames.jsonl"):
        need(t["hashes"][key]==sha(d/key),"changed receipt")
    cfg,_,m,prior,bit=load(p["image"])
    need(p["session"]==name and p["files"]==version() and p["grid"]==m["grid"] and
         p["grid_profile"]==prior and p["bit"]==bit and p["epoch"]==cfg.epoch
         and not p["metric"] and p["mode"]=="udp_live","profile error")
    rows=[json.loads(t) for t in (d/"frames.jsonl").read_bytes().splitlines()]
    need(rows,t["error"] or "no complete frames")
    need(t["validated"]==len(rows)==t["counts"]["complete"] and all(
        v["cfg_epoch"]==cfg.epoch and v["calib_id"]==0 and v["flags"]==13 and v["frac"]==6
        and (v["width"],v["height"])==(640,480) for v in rows),"incorrect wire profile")
    present={(v["frame_id"],v["certificate"]["tick"],v["crc32"]) for v in rows}
    need(all((v["frame"],v["tick"],v["crc"]) in present for v in a["probes"]),"unmatched luma probe")
    q=qualify(rows,t["counts"],t["baseline"],t["end"])
    info=reconcile(rows,a["checks"],a["probes"],a["serial"],a["counters"],cfg.epoch)
    result=dict(session=name,image=p["image"],source=sha(d/"timing.json"),error=t["error"],
         issues=q["issues"],metric=False,pass_region=bool(info["clean"] and not a["problem"]
                   and not t["error"] and not info["bad_d1"]),
         transport=q["passed_transport"],serial_error=a["problem"],serial_counts=a["counters"],
         peak=t["peak"],spool=t["spool"],frames=len(rows),wall_fps=len(rows)/(t["end"]-t["start"]),
         submitted=q,region=info,stream=burst(rows) if len(rows)>1 else {},
         photometry=summarize(a["probes"],[])["photometry"])
    if initial:save(d/"summary.json",result)
    need(get("summary.json")==result,"changed report")
    return result

def show(r):
    v=r["region"];q=r["submitted"];a=r["photometry"];o=v["optical"]
    print("PG200   640 × 480    D96 Q6    仅诊断，无毫米标定")
    print("接收完整帧 %d    整段 %.2f FPS    缺失 %s"%(r["frames"],r["wall_fps"],
          r["stream"].get("absent_ids","?")))
    print("独立连通域核验 %d / %d    采样 %d    时序帧率 %.3f FPS"%(
          v["matched"],r["frames"],v["checked"],q.get("capture_fps",0)))
    print("曝光统计对照 %d    通过 %s    串口 C1 / D1  %d / %d"%(
          o["checked"],"是" if o["confirmed"] else "否",v["c1"],v["d1"]))
    if a["n"]:print("左右亮度 %.1f / %.1f    可信 %.2f%%    显示支持 %.2f%%"%(
           a["left"]["mean"],a["right"]["mean"],a["reliable"],a["overlay"]))
    print("统计核验","通过" if r["pass_region"] else "未通过",v["issues"] or "")
    print("整链门禁","通过" if r["transport"] else "未通过",", ".join(r["issues"]))
    print("本地记录",r["session"])

if __name__=="__main__":
    ap=argparse.ArgumentParser()
    group=ap.add_mutually_exclusive_group(required=True)
    group.add_argument("--image")
    group.add_argument("--audit")
    ap.add_argument("--seconds",type=int,default=20)
    a=ap.parse_args()
    r=audit(a.audit) if a.audit else run(a.image,a.seconds)
    show(r)
    if r["error"]:raise RuntimeError(r["error"])
    if not r["pass_region"] or not r["transport"]:raise SystemExit(2)
