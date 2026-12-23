"""Check the active E99 display + PC stream without owning the UDP socket.

Serial preview status has no CRC. The independent camera and component
certificates do. Neither indicates what picture a monitor actually shows.
Only a local numeric receipt is saved after all readers close.
"""
import argparse
from collections import Counter
from http.client import HTTPConnection
import json
from pathlib import Path
import threading
import time
import zlib
from dev_pixels import require,sha,store,np,RESULTS,stamp
from udp_contest_v9 import DTYPE
from bringup import diagnostic_port,Parser,read_uart
from hdmi_link_status import counters


def sample(port):
    c=HTTPConnection("127.0.0.1",port,timeout=2.)
    try:
        c.request("GET","/live",headers={"X-OmniStereo":"studio-v11"})
        reply=c.getresponse()
        raw=reply.read(3200000)
        if reply.status==204:return None
        require(reply.status==200,"server")
        if reply.getheader("Content-Type","").startswith("application/json"):
            state=json.loads(raw)
            require(state["live"] is False and not state.get("fault"),"station fault")
            return None
        n=int.from_bytes(raw[:4],"little")
        require(1<=n<=512000 and len(raw)==4+n+2252736,"E99 byte count")
        meta=json.loads(raw[4:4+n])
        eye=memoryview(raw)[4+n:4+n+2150400]
        xyz=memoryview(raw)[4+n+2150400:]
        f=meta["frame"]
        cloud=meta["xyz8"]
        require(meta["origin"]=="hardware" and meta["live"] and f["epoch"]==99 and
             cloud["frame"]==f["id"] and zlib.crc32(eye)==cloud["raw_crc"]==f["crc"] and
             zlib.crc32(xyz)==cloud["crc"],"mixed exposures or CRC")
        v=np.frombuffer(eye,DTYPE).reshape(480,640)
        signal=[int(v[k][48:432,64:576].sum())>>10 for k in ("raw_left","raw_right")]
        return dict(pair=f["id"],points=cloud["valid"],level=meta["level"],time=meta["alert_ms"],
                  loc=meta["location_ms"],error=meta["loc_error"],commit=meta["commit_ms"],
                  delta=abs(meta["dt"]),source=signal,found=bool(meta.get("hw")),
                  face=meta["tracking"]["stable"],solid=bool(meta["tracking"].get("volume")),
                  live=meta["rates"]["counts"],tick=int(f["tick"]))
    finally:c.close()


def results(rows,serial,errors):
    report=counters(serial,errors)
    tables={k:{} for k in ("commit","regions","status")}
    duplicated=0
    for p in serial:
        book=tables.get(p["kind"])
        if book is None:continue
        if p["pair"] in book:duplicated+=1
        book[p["pair"]]=p
    counts=Counter()
    times=[]
    for r in rows:
        k=r["pair"]
        a,b,s=(tables[t].get(k) for t in tables)
        if not a or not b:
            counts["missing"]+=1
            continue
        if not (a["vts_lock"] and a["verified"] and b["ok"] and b["epoch"]==99 and
             not a["loc_errors"] and not r["error"] and b["fg"]==a["fg_pixels"] and
             r["source"]==[round(192*a["y_l"]),round(192*a["y_r"])]):
            counts["mismatch"]+=1
            continue
        counts["confirmed"]+=1
        if s and s["preview"] and s["hdmi_init"] and not s["hdmi_error"]:counts["preview"]+=1
        counts["hw"]+=int(r["found"])
        counts["face"]+=int(r["face"])
        counts["solid"]+=int(r["solid"])
        times.append([r["points"],r["delta"],r["time"],r["loc"],r["commit"]])
    checked=dict(duplicate=duplicated,malformed=errors.get("malformed",0),serial=report,reads=len(rows),
                 confirmed_counts=dict(counts))
    if times:
        checked["points_skew_alert_loc_commit"]=np.round(np.percentile(times,[0,50,100],axis=0),5).tolist()
    if len(rows)>=2:
        u,v=rows[0],rows[-1]
        advance=(v["pair"]-u["pair"])&0xffffffff
        ticks=(v["tick"]-u["tick"])&0xffffffffffffffff
        require(0<advance<10000 and ticks>0,"discontinuous session")
        delta={k:v["live"].get(k,0)-u["live"].get(k,0) for k in set(v["live"])|set(u["live"])}
        checked.update(first=u["pair"],last=v["pair"],sensor_hz=27.e6*advance/ticks,
                     intact_per_sensor_s=27.e6*delta.get("received",0)/ticks,delta=delta)
    return checked


def audit(seconds,port,uart):
    require(5<=seconds<=120 and 1024<=port<=65535,"settings")
    diagnostic_port(uart)
    stop,ready=threading.Event(),threading.Event()
    rows,serial,faults=[],[],[]
    parser=Parser()
    link=threading.Thread(target=read_uart,daemon=True,args=(uart,stop,ready,serial,parser,faults))
    link.start()
    seen=set()
    try:
        require(ready.wait(5.) and not faults,"UART")
        start=time.monotonic()
        time.sleep(.4)
        while time.monotonic()-start<seconds:
            r=sample(port)
            if r and r["pair"] not in seen:
                seen.add(r["pair"])
                rows.append(r)
            time.sleep(.19)
        time.sleep(.45)
    finally:
        stop.set()
        link.join(5.)
    require(not link.is_alive() and not faults,"UART close")
    combined=results(rows,serial,parser.counters)
    print(combined)
    dest=RESULTS/("display_join_"+stamp()+".json")
    print(dest.name,store(dest,dict(epoch=99,summary=combined,stored_images=False,
        hardware=True,seconds=seconds,source=sha(Path(__file__)))))
    verified(combined)


def verified(combined):
    count=combined["confirmed_counts"]
    h=combined["serial"]
    require(count.get("confirmed",0)==combined["reads"]==count.get("preview",0)>=10 and
        count.get("mismatch",0)==count.get("missing",0)==0 and not h["hdmi_error"] and
        h["hdmi_init"]==h["preview"]==h["pipeline"]==h["link_gate"]==h["status_count"]>0 and
        not h["uart_crc_errors"] and not combined["duplicate"] and not combined["malformed"],
        "partial verification")
    events=combined["delta"]
    span=(combined["last"]-combined["first"])&0xffffffff
    require(events.get("received",0)+events.get("missing",0)==span and
            not events.get("bad_clock",0) and not events.get("loc_errors",0) and
            not events.get("late_alerts",0) and combined["points_skew_alert_loc_commit"][2][2]<=50.,
            "counter disagreement or late alarm")


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--seconds",type=int,default=25)
    p.add_argument("--port",type=int,default=18615)
    p.add_argument("--uart",required=True)
    cfg=p.parse_args()
    audit(cfg.seconds,cfg.port,cfg.uart)
