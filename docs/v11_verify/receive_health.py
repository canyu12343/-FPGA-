"""Correlate wired discards to scheduler load. Reads counters only, no user or packet data."""
from datetime import datetime
import argparse
import json
from pathlib import Path
import statistics as stat
import time
import psutil
from station_window import status,Cable


def group(rows):
    if not rows:return None
    def col(k):return [r[k] for r in rows]
    def means(k):return [round(stat.fmean(x),3) for x in zip(*col(k))]
    return dict(n=len(rows),seconds=round(sum(col("dt")),3),max_gap=round(max(col("dt")),3),
                avg_free_mib=round(stat.fmean(col("free"))),min_free_mib=min(col("free")),
                drops=sum(col("drops")),errors=sum(col("errors")),rx=sum(col("rx")),
                busy=means("busy"),interrupt_dpc=means("irq"),irq_count=sum(col("count")))


def analyze(rows):
    return dict(all=group(rows),lost=group([r for r in rows if r["drops"]>0]),
                clean=group([r for r in rows if r["drops"]==0]))


def capture(index,duration,interval):
    if not 10<=duration<=1800 or not .1<=interval<=2:raise ValueError("measurement period")
    nic=Cable(index)
    before=psutil.cpu_times(percpu=True)
    ia=psutil.cpu_stats().interrupts
    mac=nic.read()
    until=mac["t"]+duration
    data=[]
    mark=mac["t"]
    while True:
        time.sleep(max(0.,min(interval,until-time.perf_counter())))
        now=nic.read()
        nxt=psutil.cpu_times(percpu=True)
        ib=psutil.cpu_stats().interrupts
        dt=now["t"]-mac["t"]
        if dt<=0:raise ValueError("clock")
        if len(before)!=len(nxt):raise ValueError("topology")
        busy=[];irq=[]
        for b,a in zip(before,nxt):
            busy.append(round((a.user-b.user+a.system-b.system)/dt,3))
            irq.append(round((a.interrupt-b.interrupt+a.dpc-b.dpc)/dt,3))
        cnt={k:now[k]-mac[k] for k in ("drops","errors","rx")}
        if min(cnt.values())<0:raise RuntimeError("link reset")
        v=None
        if now["t"]>=mark:
            mark=now["t"]+1.
            try:
                s=status()
                f=s["frame"]
                v=dict(live=s["live"],completed=s["counts"].get("complete"),
                       overrun=s["counts"].get("spool_overrun",0),fid=f and f["id"])
            except (TimeoutError,OSError,RuntimeError):pass
        data.append(dict(t=now["t"],dt=dt,busy=busy,irq=irq,count=ib-ia,
                         free=psutil.virtual_memory().available//1048576,state=v,**cnt))
        mac=now;before=nxt;ia=ib
        if now["t"]+interval*.1>=until:break
    return data


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--interface",type=int,required=True)
    p.add_argument("--seconds",type=float,default=120)
    p.add_argument("--interval",type=float,default=.25)
    a=p.parse_args()
    data=capture(a.interface,a.seconds,a.interval)
    result=analyze(data)
    root=Path(__file__).resolve().parents[2]/"board_test_kit/results_v11"
    dest=root/datetime.now().strftime("receive_health_%Y%m%d_%H%M%S_%f")
    dest.mkdir()
    with (dest/"report.json").open("x") as h:json.dump(dict(summary=result,rows=data),h,allow_nan=False)
    print(dest.name,json.dumps(result))
