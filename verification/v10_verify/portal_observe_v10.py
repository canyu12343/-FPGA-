"""Passively sample local viewer counters. Never request a frame or keep the receiver open."""
from port_idle_trial import get
from pathlib import Path
from datetime import datetime
import http.client,json,time,hashlib,sys
ROOT=Path(__file__).resolve().parents[2]
SIM=ROOT/".sim_out/v10"
ARCHIVE=ROOT/"board_test_kit/results_v10"
API=Path(__file__).with_name("live_portal_v10.py")
GUI=ROOT/"software/host_pc/geometry_v10/live_portal_v10.html"
def pins():
    return {f.name:hashlib.sha256(f.read_bytes()).hexdigest() for f in (Path(__file__),API,GUI,SIM/"active_grid_v10.json")}
def probe(c,ref):
    row=get(16)
    if (row.description,bytes(row.addr))!=ref or row.speed!=1_000_000_000 or row.oper!=5:raise RuntimeError("link")
    t=time.perf_counter()
    c.request("GET","/health")
    r=c.getresponse()
    if r.status!=200 or r.getheader("Content-Type")!="application/json":raise RuntimeError("service")
    msg=json.loads(r.read(2048))
    m=msg.get("last") or {}
    return dict(t=t,elapsed=time.perf_counter()-t,drop=row.drop,bad=row.bad,arrivals=row.unicast,
       age=msg["age_ms"],udp=msg["udp"],status=msg["state"],requests=msg["draws"],bytes=msg["bytes"],
       frame={k:m[k] for k in ("got","uptime","incomplete","absent","seq","crc","rx","epoch") if k in m})
def stats(rows):
    z=[r for r in rows if r["frame"] and r["frame"]["got"]>0 and r["age"]<300]
    if len(z)<3:return dict(valid=False,why="no continuous view")
    if not all(r["udp"] for r in rows) or any(a["frame"]["uptime"]>b["frame"]["uptime"] or
          a["frame"]["got"]>b["frame"]["got"] for a,b in zip(z,z[1:])):
        return dict(valid=False,why="preview paused or restarted")
    start,end=z[0],z[-1]
    gap=end["t"]-start["t"]
    a,b=start["frame"],end["frame"]
    diff=((b["seq"]-a["seq"])&0xffffffff)
    received=b["got"]-a["got"]
    if abs(diff-30*gap)>12 or not received:return dict(valid=False,why="frame or clock discontinuity")
    inc=[y["frame"]["absent"]-x["frame"]["absent"] for x,y in zip(z,z[1:])]
    return dict(valid=True,seconds=round(gap,3),frames=received,span=diff,
       absent=b["absent"]-a["absent"],delta=diff-received,
       near_discard=sum(v for v,x,y in zip(inc,z,z[1:]) if y["drop"]!=x["drop"]),
       rx_fps=round(received/gap,3),request_fps=round((end["requests"]-start["requests"])/gap,3),
       local_mbytes=round((end["bytes"]-start["bytes"])*1.e-6/gap,3),
       errors=(end["bad"]-start["bad"])&0xffffffff,dropped=(end["drop"]-start["drop"])&0xffffffff,
       crc=b["crc"]-a["crc"],incomplete=b["incomplete"]-a["incomplete"],
       longest_http_ms=round(max(r["elapsed"] for r in rows)*1000,2))
def run(seconds):
    if not 4<=seconds<=600:raise ValueError("seconds")
    tag="portal_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    print(tag,flush=True)
    c=http.client.HTTPConnection("127.0.0.1",18611,timeout=3)
    r=get(16)
    if r.kind!=6:raise RuntimeError("not wired")
    sig=pins()
    link=(r.description,bytes(r.addr))
    rows=[]
    start=time.perf_counter()
    try:
        while True:
            rows.append(probe(c,link))
            if time.perf_counter()-start>=seconds:break
            time.sleep(.25)
    finally:c.close()
    out=stats(rows)
    if sig!=pins():raise RuntimeError("evidence changed")
    with (ARCHIVE/(tag+".json")).open("x",encoding="utf8") as f:
        json.dump(dict(session=tag,pins=sig,results=out,rows=rows),f,sort_keys=True)
    print(out,flush=True)
if __name__=="__main__":run(int(sys.argv[1]))
