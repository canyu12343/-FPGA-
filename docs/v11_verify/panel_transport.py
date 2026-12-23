"""Check a Guard E99 unicast stream while the board drives HDMI directly.

An explicit --read-live argument is required for all hardware access. This
monitor cannot program the board or send commands. It never writes pictures,
Q6 arrays, point clouds, serial lines or packet data to disk. It is separate
from the original qualification program and cannot activate an optical profile.
"""
from pathlib import Path
from collections import deque
from concurrent.futures import ThreadPoolExecutor
import argparse
import hashlib
import threading
import time
import bringup as oracle
from dev_pixels import store,sha,stamp,require,RESULTS,cv2
from live_binding import decode,stats
from contest_record_v9 import receipt
from geometry_v11 import grid_cache,isolated_input
from geometry_v11.quality import cloud_input,metric_wire,panel_regions


def versions(reader):
    return dict(receiver=cloud_input.versions(reader),regions=panel_regions.version(),
                oracle=sha(Path(oracle.__file__)),monitor=sha(Path(__file__)))


def verify_one(kernel,geom,frame,reference):
    t0=time.perf_counter()
    row=panel_regions.inspect(kernel,geom,frame)
    t1=time.perf_counter()
    if reference:
        old=oracle.witness(geom,frame)
        for key in sorted(set(old)|set(row)):
            if key=="ms":continue
            require(key in old and key in row and old[key]==row[key],"host oracles differ on "+key)
    return row,t0,t1,time.perf_counter()


class Audit:
    """Own each complete frame until its audit finishes. Never reuse a previous result."""
    def __init__(self,geom,pool,compare=42,limit=6):
        require(1<=limit<=32 and compare>=1,"bad audit policy")
        self.kernel=panel_regions.library()
        self.geom=geom
        self.pool=pool
        self.limit=limit
        self.compare=compare
        self.pending=deque()
        self.rows=[]
        self.samples=[]
        self.contacts=[]
        self.spot=0
        self.high=0
        self.resets=0

    def invalidate(self,gen):
        # No tracking or prediction state. In-flight checks for the old
        # generation still contribute to the totals and their own identities.
        self.resets+=1

    def next(self,gen,f,counts):
        while self.pending and (len(self.pending)>=self.limit or self.pending[0][-1].done()):
            self.take()
        require(counts["complete"]==len(self.rows)+1,"unexpected delivery order")
        cross=len(self.rows)%self.compare==0
        self.spot+=int(cross)
        r=receipt(f)
        self.rows.append(r)
        self.pending.append((time.perf_counter(),gen,self.pool.submit(verify_one,self.kernel,self.geom,f,cross)))
        self.high=max(self.high,len(self.pending))

    def take(self):
        sent,gen,future=self.pending.popleft()
        row,begin,end,checked=future.result()
        arrived=self.rows[len(self.samples)]
        require((arrived["frame_id"],arrived["certificate"]["tick"],arrived["crc32"])==
                (row["pair"],row["tick"],row["crc32"]),"delivery identity")
        self.contacts.append((gen,sent,begin,end,checked))
        self.samples.append(row)

    def finish(self):
        while self.pending:self.take()
        require(len(self.rows)==len(self.samples),"lost audit")

    def metrics(self):
        return dict(queue_peak=self.high,limit=self.limit,cross_checked=self.spot,
                    invalidations=self.resets,queue_ms=stats([(b-a)*1000 for _,a,b,_,_ in self.contacts]),
                    audit_ms=stats([(b-a)*1000 for _,_,a,b,_ in self.contacts]),
                    all_ms=stats([(b-a)*1000 for _,a,_,_,b in self.contacts]))


def make_receiver(geom,grid,reader,audit):
    digest=hashlib.sha256(grid).hexdigest()
    require(geom.wire.epoch==99 and reader in ("direct","wide","iocp"),"unknown input")
    rx=cloud_input.publisher(geom.wire,grid,digest,reader)
    require(type(rx.dec) is metric_wire.Decoder and type(rx).accept is metric_wire.Source.accept,
            "E99 byte checker required")
    plan=grid_cache.Plan(grid)
    require(plan.digest==digest,"map changed")
    rx.dec.rows=plan.check
    rx.delivery=audit
    return rx


def cadence(times,start,end):
    """Whole host seconds from socket binding, plus every adjacent delivery gap."""
    require(end>=start,"clock reversal")
    counts=[0]*int(end-start)
    for t in times:
        if not start<=t<=end:raise ValueError("unexpected delivery interval")
        n=int(t-start)
        if n<len(counts):counts[n]+=1
    gaps=[1000*(b-a) for a,b in zip([start]+times,times+[end])]
    require(min(gaps)>=0,"unordered completion")
    return dict(whole_seconds=counts,min_hz=min(counts,default=0),gap_ms=stats(gaps))


def grade(summary,timing,nominal):
    """Integrity, throughput and continuity are independent claims."""
    rates=summary["rate"]
    n=summary["validated"]
    per=timing["audit_elapsed"]
    receipt_hz=rates.get("delivered_hz",0) or 0
    sensor=rates.get("sensor_hz",0) or 0
    matched=summary["matched"]
    exact=bool(summary["hardware_matches"] and matched==n==summary["sampled"] and n>=120
               and timing["checks"]["cross_checked"] and timing["elapsed"]>=10)
    pace=bool(exact and rates["wall_hz"]>=30 and matched/per>=30 and receipt_hz>=30
              and abs(sensor-nominal)<.25)
    complete=bool(pace and summary["continuous"] and not timing["spool"]["recoveries"]
                  and not timing["rebinds"] and not rates["missing"] and not rates["reordered"]
                  and summary["indications"].get("lost_delta")==0 and not timing["loss_after_open"]
                  and timing["delivered"]["min_hz"]>=30 and timing["audited"]["min_hz"]>=30
                  and timing["delivered"]["gap_ms"]["max"]<=100
                  and timing["audited"]["gap_ms"]["max"]<=100)
    return dict(verified_rows=exact,throughput_30=pace,unbroken_30=complete,
                unbroken_40=complete and min(timing[k]["min_hz"] for k in ("delivered","audited"))>=40
                            and matched/per>=40 and rates["wall_hz"]>=40 and receipt_hz>=40,
                matched_including_drain_hz=round(matched/per,4),nominal=nominal,
                physical_screen_observed=False,box_accuracy_verified=False)


def check_receipt(wired):
    info,geom,grid=decode(wired)
    run=info["run"]
    require(run.startswith(("guard30_","guard42_")) and geom.wire.epoch==99,"Guard only")
    root=RESULTS/wired
    receipt_time=(root/"result.txt").stat().st_mtime_ns
    for pattern in ("wired_*","eyes_program_*"):
        for other in RESULTS.glob(pattern):
            log=other/"load.log"
            require(other==root or not log.exists() or log.stat().st_mtime_ns<=receipt_time,
                    "a more recent SRAM load attempt exists")
    return info,geom,grid


def live(wired,seconds,reader,threads):
    require(12<=seconds<=300 and threads in (1,2,3),"duration or threads")
    cv2.setNumThreads(1)
    binding,geom,grid=check_receipt(wired)
    hz=42 if binding["run"].startswith("guard42_") else 30
    original=versions(reader)
    oracle.diagnostic_port("COM9")
    d=RESULTS/("panel_transport_"+stamp())
    require(d.resolve()==d,"result path")
    d.mkdir()
    print(d.name,flush=True)
    store(d/"start.json",dict(binding=binding,reader=reader,seconds=seconds,versions=original,workers=threads))
    uart_stop,ready,stop=threading.Event(),threading.Event(),threading.Event()
    packets,problem=[],[]
    parser=oracle.Parser()
    uart=threading.Thread(target=oracle.read_uart,
                          args=("COM9",uart_stop,ready,packets,parser,problem),daemon=True)
    with ThreadPoolExecutor(max_workers=threads,thread_name_prefix="panel") as pool:
        audit=Audit(geom,pool,hz,limit=threads*3)
        rx=make_receiver(geom,grid,reader,audit)
        clock=[]
        def on_bound():
            clock.append(time.perf_counter())
            timer.start()
        timer=threading.Timer(seconds,stop.set)
        timer.daemon=True
        uart.start()
        try:
            require(ready.wait(5) and not problem,"serial receiver startup")
            rebinds=isolated_input.pump(rx,stop,isolated_input.bound_socket,on_bound)
            end=time.perf_counter()
            elapsed=end-clock[0]
            audit.finish()
            duration=time.perf_counter()-clock[0]
        finally:
            stop.set()
            timer.cancel()
            uart_stop.wait(.23)
            uart_stop.set()
            uart.join(3.)
            if uart.is_alive():problem.append("UART_timeout")
    require(versions(reader)==original,"changed monitor")
    checks=audit.metrics()
    counts=dict(rx.dec.counts)
    startup=rx.baseline or {}
    loss={k:v-startup.get(k,0) for k,v in counts.items() if k!="complete" and v!=startup.get(k,0)}
    evidence=store(d/"numeric.json",dict(rows=audit.rows,samples=audit.samples,
                serial=packets,problem=problem,execution=audit.contacts))
    sent=[r[1] for r in audit.contacts]
    # Report ordered verification. Completed jobs behind an earlier one
    # cannot advance a displayed or externally consumed sequence.
    done=[]
    for *_,checked in audit.contacts:done.append(max(checked,done[-1] if done else clock[0]))
    timing=dict(elapsed=elapsed,audit_elapsed=duration,counts=counts,validated=rx.dec.validated,
                delivered=cadence(sent,clock[0],end),audited=cadence(done,clock[0],clock[0]+duration),
                peak=rx.high_water,max_delay=rx.max_delay,spool=rx.details(),failure=rx.failure,
                rebinds=rebinds,checks=checks,loss_after_open=loss,initial=startup,evidence=evidence)
    store(d/"timing.json",timing)
    result=oracle.check(binding,audit.rows,audit.samples,packets,parser.counters,problem,timing)
    result.update(timing=sha(d/"timing.json"),panel=grade(result,timing,hz))
    store(d/"summary.json",result)
    print("VALID",result["validated"],"MATCH",result["matched"],"issues",result["hardware_errors"],
          "counts",counts,"rate",result["rate"])
    print("AUDIT",checks,"UDP",rx.high_water,rx.failure,rx.details())
    print("MIN per full second",timing["delivered"]["min_hz"],timing["audited"]["min_hz"])
    print("RESULT",result["panel"])
    return result["panel"]["unbroken_30"]


if __name__=="__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("wired")
    cli.add_argument("--read-live",action="store_true",required=True)
    cli.add_argument("--seconds",type=int,default=30)
    cli.add_argument("--reader",choices=("direct","wide","iocp"),default="direct")
    cli.add_argument("--workers",type=int,choices=(1,2,3),default=2)
    a=cli.parse_args()
    raise SystemExit(0 if live(a.wired,a.seconds,a.reader,a.workers) else 1)
