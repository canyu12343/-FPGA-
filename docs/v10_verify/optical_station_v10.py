"""Preview on the selected physical grid. Never operate COM, JTAG or a camera.

Timed engineering trials keep an independently replayable frame ledger. A
normal untimed viewer uses counters and a bounded rolling FPS window only.
Neither path writes image rasters.
"""
from row_station import (Display,Record,open_view,ROOT,ARCHIVE,sys,np,cv2,need,Path,json,
     sha,profile,row_input,rates,identity,STALE,dump,SOURCE,socket,burst,WINDOW,qualify,
     datetime,deque,Counter,threading,time,re,argparse,sources,save)
from optical_live_v10 import verified_policy
from active_receiver_v10 import current
from geometry_v10 import optical_panel as panel

def fingerprint():
    return dict(base=sources(),station=sha(Path(__file__)),check=verified_policy(),
                panel=sha(Path(panel.__file__)),selector=sha(Path(__file__).with_name("active_receiver_v10.py")))

class Screen(Display):
    def __init__(self,epoch,view):
        super().__init__(epoch)
        self.panel=panel.OpticalPanel(epoch,view)
        self.blank=self.panel.idle()
        self.single=0.
        self.checked=0
    def deliver(self,f,metrics,rec,missing):
        v=super().deliver(f,metrics,rec,missing)
        if v and self.panel.last_policy is not None:
            self.note["check_"+str(self.panel.last_policy)]+=1
            if self.panel.last_single is not None:
                self.single+=self.panel.last_single
                self.checked+=1
        if self.expiry not in ("visible","hold"):self.panel.filter.reset()
        return v

class Tally:
    def __init__(self):
        self.count=0
    def __len__(self):return self.count

class Memory:
    def __init__(self):
        self.rows=Tally()
        self.rendered=0
        self.last=None
    def collect(self,rx):
        fresh=rx.drain()[0]
        self.rows.count+=len(fresh)
        return fresh
    def shown(self,f):
        if f is not None and self.last!=identity(f):
            self.last=identity(f)
            self.rendered+=1
    def close(self,rx):self.collect(rx)

def trial(seconds=0,view=0):
    need(0<=seconds<=600 and view in (0,1,2),"wrong duration or policy")
    p=current()
    files=fingerprint()
    cfg,grid,m=profile(p["run"])
    rx=row_input.RowInput(cfg,grid,m["grid"])
    cv2.setNumThreads(1)
    cv2.setUseOptimized(True)
    ui=Screen(cfg.epoch,view)
    measured=bool(seconds)
    desc="双目核对 / 连续两帧 / 局部支持"
    print("PG200   VGA   D96 Q6    仅诊断，无毫米标定。仅显示校验完整的实板图像。")
    print("1–5 视图，F 切换"+desc+"，R 切原图，G 调亮，C 配色，Esc 退出。",flush=True)
    if measured:
        d=ARCHIVE/("rowwire_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
        need(d.resolve()==d,"redirect")
        d.mkdir()
        print(d.name,flush=True)
        save(d/"profile.json",dict(type="optical_view",active=p,session=d.name,
                    seconds=seconds,initial=view,files=files,metric=False,mode="physical"))
        rec=Record(d)
    else:rec=Memory()
    start=time.perf_counter()
    stop=threading.Event()
    metrics=(0.,0.)
    next_rate=0.
    readings,views=deque(),deque()
    worker=None
    failure=""
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sock:
        try:
            open_view(ui)
            sock.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,16<<20)
            sock.settimeout(.045)
            sock.bind(("",SOURCE[1]))
            bound=time.perf_counter()
            worker=threading.Thread(target=rx.run,args=(sock,stop),daemon=True)
            worker.start()
            while True:
                now=time.perf_counter()
                if measured and now-start>=seconds:break
                need(not rx.closed,rx.failure or "receiver closed")
                if measured:
                    idx=len(rec.rows)
                    rec.collect(rx)
                    batch0=rec.rows[idx:]
                else:batch0=rec.collect(rx)
                readings.extend(r["seconds"] for r in batch0)
                _,batch,_,counts=rx.read(now)
                if now>=next_rate:
                    window=max(.5,min(3.,now-bound))
                    for history in (readings,views):
                        while history and history[0]<now-window:history.popleft()
                    metrics=(len(readings)/window,len(views)/window)
                    next_rate=now+.30
                if ui.deliver(batch[-1] if batch else None,metrics,rec,counts.get("incomplete",0)):
                    views.append(time.perf_counter())
                key=cv2.waitKeyEx(1)
                if key==27 or cv2.getWindowProperty(WINDOW,cv2.WND_PROP_VISIBLE)<1:break
                ui.key(key)
        except KeyboardInterrupt:pass
        except Exception as exc:failure=str(exc) or type(exc).__name__
        finally:
            stop.set()
            if worker and worker.ident is not None:worker.join(2)
            end=time.perf_counter()
            cv2.destroyAllWindows()
            rec.close(rx)
            if worker and worker.is_alive():failure="timeout"
            if rx.failure:failure=rx.failure
    if not measured:
        print("本次完整接收 %d 帧，显示 %d 帧。"%(len(rec.rows),rec.rendered))
        need(not failure,failure)
        return
    raw=dict(start=start,end=end,error=failure,counts=dict(rx.dec.counts),baseline=rx.baseline,
             validated=rx.dec.validated,shown=rec.rendered,spool=rx.details(),peak=rx.high_water,
             max_delay_ms=rx.max_delay*1000,events=dict(ui.note),draw_max_ms=ui.worst*1.e3,
             coverage=ui.covered/max(1,ui.note["mode_0"]) if ui.note["mode_0"] else None,
             single=ui.single/ui.checked if ui.checked else None,
             hashes={k:sha(d/k) for k in ("profile.json","frames.jsonl","submissions.jsonl")})
    save(d/"timing.json",raw)
    need(current()==p,"active image changed")
    return audit(d.name,True)

def audit(name,initial=False):
    need(re.fullmatch(r"rowwire_\d{8}_\d{6}_\d{6}",name),"session id")
    d=ARCHIVE/name
    need(d.resolve()==d,"redirect")
    read=lambda k:json.loads((d/k).read_bytes())
    a,b=read("profile.json"),read("timing.json")
    need(a["type"]=="optical_view" and a["session"]==name and not a["metric"] and
         a["mode"]=="physical" and a["files"]==fingerprint(),"wrong station")
    for k in ("profile.json","frames.jsonl","submissions.jsonl"):
        need(b["hashes"][k]==sha(d/k),"changed ledger")
    r=a["active"]
    from active_receiver_v10 import build
    need(r==build(r["bundle"],r["session"]),"invalid physical profile")
    events=b["events"]
    lines=lambda f:[json.loads(x) for x in (d/f).read_bytes().splitlines()]
    rows=lines("frames.jsonl")
    need(rows,b["error"] or "no complete frames")
    posts=lines("submissions.jsonl")
    need(b["validated"]==len(rows)==b["counts"]["complete"] and all(
        (v["cfg_epoch"],v["calib_id"],v["flags"],v["width"],v["height"],v["frac"])==
        (r["epoch"],0,13,640,480,6) for v in rows),"stream")
    post=rates(rows,posts,b["shown"],b["start"],b["end"])
    need(post["clears"]==events.get("clears",0) and
        sum(events.get("mode_"+str(i),0) for i in range(5))==post["shown"] and
        sum(events.get("check_"+str(i),0) for i in range(3))==events.get("mode_0",0),"display")
    q=qualify(rows,b["counts"],b["baseline"],b["end"])
    z=dict(session=name,image=r["image"],source=sha(d/"timing.json"),error=b["error"],metric=False,
          submitted=q,issues=q["issues"],qualified=bool(q["passed_transport"] and not b["error"]),
          post=post,wire=q.get("wire_faults"),validated=b["validated"],events=events,peak=b["peak"],
          coverage=b["coverage"],single=b["single"],max_ms=b["draw_max_ms"],
          cc_errors=sum(v["certificate"]["loc_error"] for v in rows),
          stream=burst(rows) if len(rows)>1 else {})
    if initial:save(d/"summary.json",z)
    need(z==read("summary.json"),"changed audit")
    return z

def show(r):
    v=r["post"]
    print("完整接收 %d    显示 %d    %.2f / %.2f FPS    缺 %s 帧    清屏 %d 次"%
          (r["validated"],v["shown"],v["wall_receive_fps"],v["wall_submit_fps"],r["stream"].get("absent_ids","?"),v["clears"]))
    print("着色比率",r["coverage"],"连通错误",r["cc_errors"],"整链门禁","通过" if r["qualified"] else r["issues"])
    need(not r["error"],r["error"])

if __name__=="__main__":
    ap=argparse.ArgumentParser()
    ap.add_argument("--seconds",type=int,default=0)
    ap.add_argument("--view",type=int,choices=range(3),default=0)
    ap.add_argument("--check",action="store_true")
    ap.add_argument("--audit")
    a=ap.parse_args()
    try:
        if a.check:
            p=current()
            f=fingerprint()
            print("已核验",p["image_mode"],p["image"],"行网格",p["epoch"],"核对程序",f["check"]["implementation"]["cpp"])
        else:
            result=audit(a.audit) if a.audit else trial(a.seconds,a.view)
            if result:
                show(result)
                if not result["qualified"]:raise SystemExit(2)
    except (OSError,RuntimeError,ValueError) as e:
        print("实板预览无法继续，请检查固件、网口或当前接收窗口。",e,flush=True)
        raise SystemExit(1)
