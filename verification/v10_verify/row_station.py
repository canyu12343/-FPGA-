"""PG200 OSC9 nonmetric experiment. Validate the actual grid on every frame."""
from row_observation import (ROOT,ARCHIVE,sys,np,cv2,need,Path,json,sha,reg,
                             profile,observe,optical,summarize,row_input)
from station_meter import (rates,identity,STALE,dump,SOURCE,socket)
from live_rate import burst
from signal_station import Screen,WINDOW
from geometry_v10.row_panel import RowPanel,X,Y,DW,DH
from geometry_v10.signal_panel import point
from contest_record_v9 import qualify
from quick_health import read_uart,compare,serial
from datetime import datetime
from collections import deque,Counter
import threading,time,sys,re,argparse,os

def sources():
    root=ROOT/"software/host_pc"
    return dict(reader=row_input.version(),driver=sha(Path(__file__)),
          ui={k:sha(root/"geometry_v10"/(k+".py")) for k in
              ("row_panel","signal_panel","stream_dashboard","camera_status","vertical_fit")},
          protocol={k:sha(root/(k+".py")) for k in
                    ("udp_contest_v9","contest_record_v9","contest_native_v9","udp_depth_v9")},
          audit={k:sha(Path(__file__).with_name(k+".py")) for k in
                 ("row_observation","quick_health","station_meter","live_rate","hold_station","signal_station")})

def save(dest,data):
    with dest.open("x",encoding="utf8") as fp:fp.write(dump(data)+"\n")

class Display(Screen):
    def __init__(self,epoch):
        super().__init__()
        self.panel=RowPanel(epoch)
        self.blank=self.panel.idle()
    def click(self,event,x,y,flags,user):
        if event!=cv2.EVENT_LBUTTONDOWN or self.item is None or self.expiry!="visible":return
        p=self.panel
        if p.mode!=4:return super().click(event,x,y,flags,user)
        if X<=x<X+DW and Y<=y<Y+DH:
            center=240 if p.uv is None else p.uv[1]
            start=max(0,min(240,center-120))
            p.uv=(int((x-X+.5)*640/DW),start+int(((y-Y)%288+.5)*240/288))
            self.redraw=True

class Record:
    def __init__(self,d):
        self.rows=[]
        self.rendered=0
        self.last=None
        self.log=(d/"frames.jsonl").open("x",encoding="utf8")
        self.timeline=(d/"submissions.jsonl").open("x",encoding="utf8",buffering=1)
    def collect(self,rx):
        fresh,_=rx.drain()
        for r in fresh:
            self.log.write(dump(r)+"\n")
            self.rows.append(r)
        if fresh:self.log.flush()
    def shown(self,f):
        now=time.perf_counter()
        if f is None:self.timeline.write(dump([now])+"\n")
        elif self.last!=identity(f):
            self.last=identity(f)
            self.rendered+=1
            self.timeline.write(dump([now,*self.last])+"\n")
    def close(self,rx):
        self.collect(rx)
        self.log.close()
        self.timeline.close()

def open_view(ui):
    need(Path(cv2.__file__).resolve().is_relative_to(ROOT/".sim_out/v10/osc9_gui")
         and "WIN32UI" in cv2.getBuildInformation(),"project GUI only")
    cv2.namedWindow(WINDOW,cv2.WINDOW_NORMAL|cv2.WINDOW_KEEPRATIO)
    cv2.resizeWindow(WINDOW,1216,707)
    cv2.setMouseCallback(WINDOW,ui.click)
    cv2.imshow(WINDOW,ui.blank)
    cv2.waitKeyEx(1)

def run(image,seconds,gui,uart,optics):
    need(0<=seconds<=3600 and (seconds or gui) and not (gui and optics) and
         (not uart or (0<seconds<=300)),"invalid mode")
    cfg,grid,m=profile(image)
    rx=row_input.RowInput(cfg,grid,m["grid"])
    cv2.setNumThreads(1)
    cv2.setUseOptimized(True)
    d=ARCHIVE/("rowwire_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
    need(d.resolve()==d,"linked session")
    d.mkdir()
    print(d.name,flush=True)
    meta=dict(run=image,epoch=cfg.epoch,profile="row_diagnostic",metric=False,session=d.name,
              gui=gui,serial=uart,seconds=seconds,optics=optics,grid_hash=m["grid"],
              reader_sources=sources(),mode="live_udp",simulated=False)
    save(d/"profile.json",meta)
    stop,quit_port,ready=(threading.Event() for _ in range(3))
    comm=serial.Parser()
    packets,problem=[],[]
    worker=None
    bus=None
    if uart:
        bus=threading.Thread(target=read_uart,args=("COM9",quit_port,ready,packets,comm,problem),daemon=True)
    ui=Display(cfg.epoch) if gui else None
    log=Record(d)
    metrics=(0.,0.)
    next_rate=next_probe=0.
    readings,views=deque(),deque()
    obs=[]
    samples=[]
    sample_key=None
    fail=""
    start=time.perf_counter()
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sock:
        try:
            if gui:open_view(ui)
            if bus:
                bus.start()
                need(ready.wait(3),"COM9 opening timeout")
            sock.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,16<<20)
            sock.settimeout(.045)
            sock.bind(("",SOURCE[1]))
            bound=time.perf_counter()
            worker=threading.Thread(target=rx.run,args=(sock,stop),daemon=True)
            worker.start()
            while True:
                now=time.perf_counter()
                if seconds and now-start>=seconds:break
                if rx.closed:raise RuntimeError(rx.failure or "closed")
                idx=len(log.rows)
                log.collect(rx)
                for r in log.rows[idx:]:readings.append(r["seconds"])
                _,batch,_,counts=rx.read(now)
                f=batch[-1] if batch else None
                if now>=next_rate:
                    w=max(.5,min(3.,now-bound))
                    for seq in (readings,views):
                        while seq and seq[0]<now-w:seq.popleft()
                    metrics=(len(readings)/w,len(views)/w)
                    next_rate=now+.30
                if gui:
                    if ui.deliver(f,metrics,log,counts.get("incomplete",0)):views.append(time.perf_counter())
                    k=cv2.waitKeyEx(1)
                    if k==27 or cv2.getWindowProperty(WINDOW,cv2.WND_PROP_VISIBLE)<1:break
                    ui.key(k)
                else:
                    if f is not None and now>=next_probe and sample_key!=identity(f) and 0<=now-f["seconds"]<.10:
                        sample_key=identity(f)
                        next_probe=now+(.60 if optics else .18)
                        samples.append(observe(f))
                        if optics:obs.append(optical(f,np.asarray(m["coefficients"])))
                    stop.wait(.006)
        except KeyboardInterrupt:pass
        except Exception as exc:fail=str(exc) or type(exc).__name__
        finally:
            stop.set()
            if worker is not None and worker.ident is not None:worker.join(2)
            end=time.perf_counter()
            if bus is not None and bus.ident is not None:
                if not fail:quit_port.wait(.2)
                quit_port.set()
                bus.join(2)
                if bus.is_alive():problem.append("COM9 thread timeout")
            if gui:cv2.destroyAllWindows()
            log.close(rx)
            if worker is not None and worker.is_alive():fail="reader timeout"
            if rx.failure:fail=rx.failure
    save(d/"observations.json",dict(rows=samples,obs=obs,serial=packets,counts=dict(comm.counters),problem=problem))
    raw=dict(start=start,end=end,error=fail,shown=log.rendered,counts=dict(rx.dec.counts),
             validated=rx.dec.validated,baseline=rx.baseline,spool=rx.details(),peak=rx.high_water,
             max_delay_ms=rx.max_delay*1000,events=dict(ui.note) if ui else {},
             coverage=ui.covered/max(1,ui.note["mode_0"]) if ui and ui.note["mode_0"] else None,
             hashes={k:sha(d/k) for k in ("profile.json","frames.jsonl","submissions.jsonl","observations.json")})
    save(d/"timing.json",raw)
    return audit(d.name,True)

def audit(name,initial=False):
    need(re.fullmatch(r"rowwire_\d{8}_\d{6}_\d{6}",name),"session name")
    d=ARCHIVE/name
    need(d.resolve()==d,"redirect")
    read=lambda k:json.loads((d/k).read_bytes())
    lines=lambda k:[json.loads(t) for t in (d/k).read_bytes().splitlines()]
    meta,raw=read("profile.json"),read("timing.json")
    cfg,_,m=profile(meta["run"])
    need(meta["reader_sources"]==sources() and meta["session"]==name and not meta["metric"]
         and meta["profile"]=="row_diagnostic" and meta["mode"]=="live_udp" and not meta["simulated"]
         and meta["epoch"]==cfg.epoch and meta["grid_hash"]==m["grid"],"wrong grid reader")
    for k in ("profile.json","frames.jsonl","submissions.jsonl","observations.json"):
        need(raw["hashes"][k]==sha(d/k),"changed evidence")
    rows=lines("frames.jsonl")
    posts=lines("submissions.jsonl")
    if not rows:raise ValueError(raw["error"] or "no complete verified row frames")
    need(raw["validated"]==len(rows)==raw["counts"]["complete"] and all(
             r["cfg_epoch"]==cfg.epoch and r["calib_id"]==0 and r["flags"]==13 and
             (r["width"],r["height"],r["frac"])==(640,480,6) for r in rows),"frame profile")
    need(meta["gui"] or not posts,"headless output")
    calc=rates(rows,posts,raw["shown"],raw["start"],raw["end"])
    need(raw["events"].get("clears",0)==calc["clears"] and
         sum(raw["events"].get("mode_"+str(j),0) for j in range(5))==calc["shown"],"presentation")
    q=qualify(rows,raw["counts"],raw["baseline"],raw["end"])
    index={(v["frame_id"],v["certificate"]["tick"],v["crc32"]) for v in rows}
    a=read("observations.json")
    need(all((v["frame"],v["tick"],v["crc"]) in index for v in a["rows"]+a["obs"]),"no matched frame")
    info=summarize(a["rows"],a["obs"])
    joined=compare(a["rows"],a["serial"],a["counts"]) if meta["serial"] else None
    if joined and a["problem"]:joined.update(confirmed=False,problem=a["problem"])
    res=dict(session=name,run=meta["run"],epoch=cfg.epoch,metric=False,source=sha(d/"timing.json"),
             error=raw["error"],qualified=bool(q["passed_transport"] and not raw["error"]),
             issues=q["issues"],wire=q.get("wire_faults"),events=raw["events"],coverage=raw["coverage"],
             validated=raw["validated"],peak=raw["peak"],input=raw["spool"],post=calc,
             stream=burst(rows) if len(rows)>1 else {},joined=joined,**info)
    if initial:save(d/"summary.json",res)
    need(read("summary.json")==res,"changed audit")
    return res

if __name__=="__main__":
    ap=argparse.ArgumentParser()
    g=ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--image")
    g.add_argument("--audit")
    ap.add_argument("--gui",action="store_true")
    ap.add_argument("--seconds",type=int,default=20)
    ap.add_argument("--optics",action="store_true")
    ap.add_argument("--com9",action="store_true")
    a=ap.parse_args()
    result=audit(a.audit) if a.audit else run(a.image,a.seconds,a.gui,a.com9,a.optics)
    print(dump(result),flush=True)
    if result["error"]:raise SystemExit(1)
    if not result["qualified"] or (result["joined"] and not result["joined"]["confirmed"]):raise SystemExit(2)
