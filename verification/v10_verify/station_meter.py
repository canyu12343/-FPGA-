"""Measure unique GUI submissions in the unmodified OSC9 main loop.

One clock is used for host datagram timestamps and imshow returns. There
is no optical end-to-end or vertical refresh time measurement. Do not
estimate GUI rate from packet count or borrow a smooth sub-interval.
"""
import argparse, json, math, os, socket, sys, time
from pathlib import Path
from live_rate import ROOT, audit, read, need, digest, time_stats, BASE
from contest_record_v9 import new_run, dump
from station_session_v9 import Session
from contest_native_v9 import BufferedReceiver, names
from udp_contest_v9 import Profile, SOURCE
from workstation_depth_v9 import STALE
from contest_station_v9 import main_loop, parse, METHOD, cv2

def identity(r):
    return r["generation"],r["frame_id"],r["certificate"]["tick"],r["crc32"]

def rates(rows,posts,shown,t0,t1):
    need(0<t0<t1 and math.isfinite(t1),"session clock")
    lookup={identity(r):(i,r["seconds"]) for i,r in enumerate(rows)}
    need(len(lookup)==len(rows) and all(t0<=t<=t1 for i,t in lookup.values()),"receipt time")
    dt=t1-t0
    lag=[]
    stamps=[]
    blanks=0
    i=-1
    last=t0
    for item in posts:
        tm=item[0]
        need(last<=tm<=t1,"submission time")
        last=tm
        if len(item)==1:
            blanks+=1
            continue
        key=tuple(item[1:])
        need(key in lookup,"unmatched submission")
        j,t=lookup[key]
        need(i<j and tm>=t,"reordered submission")
        i=j
        stamps.append(tm)
        lag.append(1.e3*(tm-t))
    need(shown==len(stamps),"different frame count")
    def stats(seq):
        return time_stats(seq) if seq else None
    def rate(n,ts):
        return (n-1)/(ts[-1]-ts[0]) if n>1 and ts[-1]>ts[0] else None
    complete=[r["seconds"] for r in rows]
    deltas=[1.e3*(b-a) for a,b in zip(stamps,stamps[1:])]
    wall=[t0]+stamps+[t1]
    return dict(elapsed_s=dt,frames=len(rows),shown=shown,clears=blanks,
                wall_receive_fps=len(rows)/dt,wall_submit_fps=shown/dt,
                submit_fps=rate(shown,stamps),receive_fps=rate(len(complete),complete),
                unsubmitted=len(rows)-shown,submit_intervals_ms=stats(deltas),
                silent_s=max(b-a for a,b in zip(wall,wall[1:])),
                from_last_udp_ms=stats(lag),late_submissions=sum(t>=STALE*1.e3 for t in lag))

def fingerprint():
    h=ROOT/"software/host_pc"
    return dict(driver=digest(Path(__file__)),native=digest(names()[0]),
                station={f:digest(h/(f+".py")) for f in
                ("contest_station_v9","contest_record_v9","workstation_depth_v9","contest_view_v9",
                 "station_session_v9","contest_native_v9","udp_contest_v9","udp_depth_v9")})

class Meter(Session):
    def shown(self,f):
        now=time.perf_counter()
        prior=self.rendered
        super().shown(f)
        if f is None:
            self.timeline.write(dump([now])+"\n")
        elif self.rendered>prior:
            self.timeline.write(dump([now,*identity(f)])+"\n")

def report(name):
    row=audit(name)
    p=BASE/name
    meta=read(p/"meter.json")
    summary=read(p/"summary.json")
    need(meta["source"]==row["source"] and meta["session"]==name and meta["hashes"]==fingerprint(),"provenance")
    need(meta["proof"]==digest(p/"submissions.jsonl") and meta["summary"]==digest(p/"summary.json"),"changed files")
    need(not meta["source"].endswith("headless") or not row["shown"],"unexpected submission")
    rows=[json.loads(b) for b in (p/"frames.jsonl").read_bytes().splitlines()]
    posts=[json.loads(b) for b in (p/"submissions.jsonl").read_bytes().splitlines()]
    result=rates(rows,posts,row["shown"],meta["start"],summary["end_perf_counter_s"])
    if result["receive_fps"] is not None:
        need(result["receive_fps"]==row["data"]["receive_fps"],"different receive rate")
    return dict(session=name,source=row["source"],transport=row["transport"],issues=row["issues"],
                board_id_hz=row["data"].get("observed_id_rate"),complete_percent=
                100*row["data"]["good_id_fraction"] if row["data"] else None,
                faults=summary.get("wire_faults"),spool=row["spool"],**result)

def run(seconds,gui):
    need(0<=seconds<=7200 and (seconds or gui),"give a finite headless duration")
    if gui:
        need(Path(cv2.__file__).resolve().is_relative_to(ROOT/".sim_out/v10/osc9_gui")
             and "WIN32UI" in cv2.getBuildInformation(),"enable the project-local desktop wheel")
    cfg=parse(["--buffered","--seconds",str(seconds)]+([] if gui else ["--headless"]))
    p=Profile()
    rx=BufferedReceiver(p)
    source="udp_gui" if gui else "udp_headless"
    hashes=fingerprint()
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as s:
        s.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,16<<20)
        s.bind(("",SOURCE[1]))
        s.settimeout(.045)
        d=new_run()
        print(d,flush=True)
        session=Meter(d,p,None,source=source,detector=METHOD)
        with (d/"submissions.jsonl").open("x",encoding="ascii",buffering=1) as f:
            session.timeline=f
            t=time.perf_counter()
            print("START",t,source,os.getpid(),flush=True)
            main_loop(s,None,cfg,session,rx,seconds)
        obj=dict(start=t,source=source,session=d.name,requested_s=seconds,hashes=hashes,
                 cv=cv2.__version__,summary=digest(d/"summary.json"),proof=digest(d/"submissions.jsonl"))
        with (d/"meter.json").open("x",encoding="utf-8") as f:f.write(dump(obj)+"\n")
    return report(d.name)

def test():
    rows=[dict(generation=1,frame_id=i,certificate=dict(tick=t),crc32=17,seconds=t) for i,t in enumerate([2,3,6])]
    a,b,c=[[r["seconds"]+.01,*identity(r)] for r in rows]
    out=rates(rows,[a,[4],c],2,1,7)
    need(out["wall_submit_fps"]==2/6 and out["unsubmitted"]==1 and out["clears"]==1 and
         out["late_submissions"]==0 and out["receive_fps"]==.5,"rate")
    need(rates([],[],0,1,4)["silent_s"]==3,"disconnected")
    need(rates(rows,[[4,*b[1:]]],1,1,8)["late_submissions"]==1,"late")
    for seq in ([b,b],[c,b],[a,b[:-1]],[[0]],[[8]],[[1.4,*c[1:]]]):
        try:rates(rows,seq,sum(len(x)>1 for x in seq),1,7)
        except ValueError:continue
        raise AssertionError(seq)
    print("PASS meter timing, duplicate, stale, absent, reordered and mismatched submissions",flush=True)

if __name__=="__main__":
    a=argparse.ArgumentParser()
    g=a.add_mutually_exclusive_group(required=True)
    g.add_argument("--test",action="store_true")
    g.add_argument("--audit")
    g.add_argument("--seconds",type=int)
    a.add_argument("--gui",action="store_true")
    args=a.parse_args()
    if args.test:test()
    else:
        result=report(args.audit) if args.audit else run(args.seconds,args.gui)
        print(dump(result),flush=True)
        if not result["transport"]:raise SystemExit(2)

