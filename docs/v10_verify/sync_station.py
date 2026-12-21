"""Open the socket only once the first GUI surface is ready.

A GUI initialization backlog is never counted as current traffic. Record
the whole window lifetime, including the startup delay. Uses precisely
the same OSC9 receiver, station loop, transport criteria and render meter.
"""
from station_meter import (argparse, ROOT, Path, BASE, fingerprint, Profile, Meter,
                            BufferedReceiver, main_loop, new_run, digest, dump, report, parse,
                            json, need, cv2, socket, os, sys, time, SOURCE, METHOD, read)
import threading
class Panel(Meter):
    def shown(self,f):
        super().shown(f)
        self.ready.set()

class OnReady(BufferedReceiver):
    def run(self,sock,stop):
        try:
            while not stop.is_set():
                if self.ready.wait(.015):break
            if stop.is_set():return
            sock.bind(("",SOURCE[1]))
            self.at=time.perf_counter()
            super().run(sock,stop)
        except Exception as exc:
            with self.lock:
                self.failure=str(exc)
                self.closed=True

def run(seconds):
    need(0<=seconds<=7200,"seconds")
    need(Path(cv2.__file__).resolve().is_relative_to(ROOT/".sim_out/v10/osc9_gui")
        and "WIN32UI" in cv2.getBuildInformation(),"project desktop wheel required")
    cfg=parse(["--buffered","--seconds",str(seconds)])
    p=Profile()
    rx=OnReady(p)
    source="udp_gui"
    hashes=fingerprint()
    driver=digest(Path(__file__))
    cv2.setNumThreads(1)
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as s:
        s.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,16<<20)
        s.settimeout(.045)
        d=new_run()
        print(d,flush=True)
        session=Panel(d,p,None,source=source,detector=METHOD)
        session.ready=rx.ready=threading.Event()
        rx.at=None
        with (d/"submissions.jsonl").open("x",encoding="ascii",buffering=1) as f:
            session.timeline=f
            t=time.perf_counter()
            print("START",t,source,os.getpid(),flush=True)
            main_loop(s,None,cfg,session,rx,seconds)
        obj=dict(start=t,source=source,session=d.name,requested_s=seconds,hashes=hashes,
                 cv=cv2.__version__,summary=digest(d/"summary.json"),proof=digest(d/"submissions.jsonl"),
                 driver=driver,bind=rx.at)
        with (d/"meter.json").open("x",encoding="utf-8") as f:f.write(dump(obj)+"\n")
    return verify(d.name)

def verify(name):
    info=report(name)
    receipt=read(BASE/name/"meter.json")
    need(receipt["driver"]==digest(Path(__file__)),"launcher")
    if receipt["bind"] is not None:info["startup_to_bind_ms"]=1000*(receipt["bind"]-receipt["start"])
    return info
if __name__=="__main__":
    ap=argparse.ArgumentParser()
    g=ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--seconds",type=int)
    g.add_argument("--audit")
    ap.add_argument("--gui",action="store_true")
    a=ap.parse_args()
    need(a.audit or a.gui,"GUI only")
    r=verify(a.audit) if a.audit else run(a.seconds)
    print(dump(r),flush=True)
    if not r["transport"]:raise SystemExit(2)

