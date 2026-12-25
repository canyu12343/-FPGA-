"""One live, immutable OSC9 stream with optional evidence or mono views.

Only new complete frames increment the FPS numerator. Counts, timestamps and
source hashes can be audited separately. No image, manual register, replay
or metric-mode controls are exposed by this station.
"""
from station_meter import (Meter,ROOT,BASE,Profile,STALE,cv2,Path,digest,
    fingerprint,SOURCE,read,report,new_run,need,dump,os,time,socket,argparse)
from hold_station import presentation
from geometry_v10.signal_panel import SignalPanel,point,mark
from geometry_v10.input_v10 import LocalReceiver,signature
from collections import deque,Counter
import threading

WINDOW="OmniStereo   /   PG200   /   LIVE Q6"
SOURCES=(Path(__file__),Path(__file__).with_name("hold_station.py"),
         ROOT/"software/host_pc/geometry_v10/signal_panel.py",ROOT/"software/host_pc/geometry_v10/stream_dashboard.py")

def inputs():
    return dict({p.name:digest(p) for p in SOURCES},receiver=signature())


class Screen:
    def __init__(self):
        self.panel=SignalPanel()
        self.blank=self.panel.idle()
        self.item=None
        self.render=None
        self.redraw=False
        self.expiry=None
        self.label_at=0.
        self.note=Counter()
        self.covered=0.
        self.worst=0.

    def click(self,event,x,y,flags,user):
        if event==cv2.EVENT_LBUTTONDOWN and self.item is not None and self.expiry=="visible":
            self.panel.uv=point(x,y)
            self.redraw=True

    def key(self,k):
        if self.expiry=="visible" and self.panel.key(k):
            self.redraw=True

    def deliver(self,frame,metrics,session,missing):
        now=time.perf_counter()
        fresh=frame is not None and (not self.item or frame["seconds"]>self.item["seconds"]) and (
            0<=now-frame["seconds"]<.100)
        when=self.item["seconds"] if self.item else None
        state=presentation(now,when,self.render is None)
        if fresh or (state=="visible" and self.redraw):
            self.redraw=False
            target=frame if fresh else self.item
            drawn,coverage=self.panel.draw(target,metrics,len(session.rows),missing)
            done=time.perf_counter()
            elapsed=done-target["seconds"]
            self.worst=max(self.worst,done-now)
            if 0<=elapsed<STALE:
                cv2.imshow(WINDOW,drawn)
                self.item=target
                self.render=drawn
                self.expiry="visible"
                self.label_at=target["seconds"]+.100
                if fresh:
                    prev=session.rendered
                    session.shown(target)
                    if session.rendered>prev:
                        signal=self.panel.counts
                        self.note["mode_"+str(signal["mode"])]+=1
                        self.note["low_frames"]+=signal["dark"]
                        self.note["glare_frames"]+=signal["saturated"]
                        if not self.panel.inspection:self.covered+=coverage
                        return True
                return False
            else:
                self.note["late_draw_veto"]+=1
                state=presentation(done,when,self.render is None)
                now=done
        if state=="clear":
            self.item=None
            self.panel.uv=None
            self.render=None
            self.expiry="idle"
            self.note["clears"]+=1
            session.shown(None)
            cv2.imshow(WINDOW,self.blank)
        elif state in ("hold","snapshot") and self.item and (now>=self.label_at or state!=self.expiry):
            snap=state=="snapshot"
            if snap and self.expiry!="snapshot":
                self.note["freeze_events"]+=1
                self.panel.uv=None
            self.expiry=state
            # Repaint status only. Never resubmit a held frame to the meter.
            mark(self.render, now-self.item["seconds"],self.item["frame_id"], snap)
            cv2.imshow(WINDOW,self.render)
            self.label_at=now+.08
        return False


def run(seconds):
    need(0<=seconds<=7200 and Path(cv2.__file__).resolve().is_relative_to(ROOT/".sim_out/v10/osc9_gui")
         and "WIN32UI" in cv2.getBuildInformation(),"Windows desktop wheel required")
    cv2.setNumThreads(1)
    cv2.setUseOptimized(True)
    hashes=fingerprint()
    sources=inputs()
    config=Profile()
    rx=LocalReceiver(config)
    ui=Screen()
    stop=threading.Event()
    start=time.perf_counter()
    cv2.namedWindow(WINDOW,cv2.WINDOW_NORMAL|cv2.WINDOW_KEEPRATIO)
    cv2.resizeWindow(WINDOW,1216,707)
    cv2.setMouseCallback(WINDOW,ui.click)
    cv2.imshow(WINDOW,ui.blank)
    cv2.waitKeyEx(1)
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sock:
        sock.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,16<<20)
        sock.settimeout(.045)
        sock.bind(("",SOURCE[1]))
        at=time.perf_counter()
        d=new_run()
        print(d,flush=True)
        session=Meter(d,config,None,source="udp_gui")
        with (d/"submissions.jsonl").open("x",encoding="ascii",buffering=1) as fp:
            session.timeline=fp
            print("START",start,"udp_gui",os.getpid(),flush=True)
            th=threading.Thread(target=rx.run,args=(sock,stop),daemon=True,name="OSC9-Rx")
            th.start()
            reads,draws=deque(),deque()
            metrics=(0.,0.)
            deadline=0.
            error=""
            try:
                while True:
                    now=time.perf_counter()
                    if seconds and now-start>=seconds:break
                    if rx.closed:raise RuntimeError(rx.failure or "receiver closed")
                    idx=len(session.rows)
                    session.collect(rx)
                    for row in session.rows[idx:]:reads.append(row["seconds"])
                    _,frames,_,counts=rx.read(now)
                    if now>=deadline:
                        window=max(.5,min(3.,now-at))
                        for group in (reads,draws):
                            while group and group[0]<now-window:group.popleft()
                        metrics=(len(reads)/window,len(draws)/window)
                        deadline=now+.30
                    if ui.deliver(frames[-1] if frames else None,metrics,session,counts.get("incomplete",0)):
                        draws.append(time.perf_counter())
                    k=cv2.waitKeyEx(1)
                    if k==27 or cv2.getWindowProperty(WINDOW,cv2.WND_PROP_VISIBLE)<1:break
                    ui.key(k)
            except KeyboardInterrupt:pass
            except Exception as exc:error=str(exc) or type(exc).__name__
            finally:
                stop.set()
                th.join(2)
                end=time.perf_counter()
                if th.is_alive():error="receiver thread still active"
                if rx.failure:error=rx.failure
                cv2.destroyAllWindows()
                session.finish(rx,end,error)
        k=ui.note["mode_0"]
        obj=dict(start=start,bind=at,requested_s=seconds,source="udp_gui",session=d.name,hashes=hashes,
                 cv=cv2.__version__,sources=sources,events=dict(ui.note),input_counts=rx.details(),worst_draw_ms=ui.worst*1000,
                 mean_supported_pct=ui.covered/k if k else None,display_only=True,
                 summary=digest(d/"summary.json"),proof=digest(d/"submissions.jsonl"))
        with (d/"meter.json").open("x",encoding="utf8") as f:f.write(dump(obj)+"\n")
    return verify(d.name)


def verify(name):
    r=report(name)
    m=read(BASE/name/"meter.json")
    events=m["events"]
    if name=="OSC9_20261221_180923_832361":
        # The historical session used the scalar V9 decoder. The sealed
        # source copies keep it independently auditable after the upgrade.
        src=ROOT/".sim_out/v10/signal_proof_20261221_180923"
        need(digest(BASE/name/"meter.json")=="3dfcc543624511b3fce26cde729ca60fdaa96c5d6ed00be32b714087e5c51d68",
             "historical receipt changed")
        expected={p.name:digest(src/p.name) for p in SOURCES}
    else:
        expected=inputs()
        detail=m["input_counts"]
        need(detail["capacity"]==r["spool"]["capacity"] and detail["seen"]==r["spool"]["datagrams"]
             and 0<=detail["interior"]<=detail["seen"],"spool accounting")
        if detail["recoveries"]:
            need(not r["transport"],"outage is not a transport pass")
    need(m["sources"]==expected and m["display_only"] and events.get("clears",0)==r["clears"]
         and sum(events.get("mode_"+str(j),0) for j in range(4))==r["shown"],"presentation evidence")
    return dict(r,events=events,painted=m["mean_supported_pct"],worst_draw_ms=m["worst_draw_ms"],
                input_counts=m.get("input_counts"))


if __name__=="__main__":
    ap=argparse.ArgumentParser(description=__doc__)
    g=ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--seconds",type=int)
    g.add_argument("--audit")
    g.add_argument("--test",action="store_true")
    ap.add_argument("--gui",action="store_true")
    a=ap.parse_args()
    if a.test:
        from test_signal_panel import check
        from hold_station import test
        check()
        test()
    else:
        need(a.audit or a.gui,"select live or audit")
        r=verify(a.audit) if a.audit else run(a.seconds)
        print(dump(r),flush=True)
        if not r["transport"]:raise SystemExit(2)

