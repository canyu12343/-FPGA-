"""Exercise the receiver contract without opening a camera or saving a picture.

The transport clock below is synthetic. Numerical boxes are the sealed
six-plane development observations, without using physical dimensions.
"""
import copy
from contextlib import closing
from http.client import HTTPConnection
import json
import threading
import time
from types import SimpleNamespace
import contact_history as hist
from dev_pixels import require
from studio_archive import station
from geometry_v11.studio import repeated,inspection,server
from udp_contest_v9 import CLOCK


def report(n,model,cam,start):
    def ident(i):
        return dict(id=(start+i)&0xffffffff,tick=str((int(CLOCK/30)*(start+i))&0xffffffffffffffff),
                    cal=51,epoch=97,generation=87,crc=100+n*16+i)
    items=[ident(i) for i in range(8)]
    return dict(origin="inspection",mode="measure",evidence=dict(route="review",used_reference=False,
         visibility="checked"),live=False,outcome="solid",frame=items[-1],frames=items,
         rx_generation=9,cam=cam,box=model,request=str(n))


def rejects(f,*args):
    try:f(*args)
    except ValueError:return
    raise ValueError("should have refused")


class Fake:
    closed=False
    def read(self,now):
        q=self.item["frame"]
        last=dict(frame_id=q["id"],seconds=now-.01,crc32=q["crc"],cfg_epoch=q["epoch"],
                  calib_id=q["cal"],generation=q["generation"],certificate=dict(tick=q["tick"]))
        return self.item["rx_generation"],[last],30.,{}


def protocol(reports):
    rx=Fake()
    desk=inspection.Inspection(SimpleNamespace(rx=rx,fault=False))
    def send(op,num,confirm="confirmed",ref=None):
        if num is not None:
            rx.item=reports[num]
            desk.report=inspection.Timed((rx.item,None),time.perf_counter()+12.)
            desk.state=dict(phase="ready")
        with closing(HTTPConnection("127.0.0.1",web.server_port,timeout=4.)) as client:
            token=dict(Origin=web.origin)
            token.update({"X-OmniStereo":"studio-v11","X-Upright":confirm,"X-Series":op,
                          "X-Observation":ref or rx.item["request"]})
            client.request("POST","/repeat",b"",headers=token)
            r=client.getresponse()
            return json.loads(r.read()) if r.status==200 else r.status
    web=server.Server(None,desk,None,port=0)
    worker=threading.Thread(target=web.serve_forever,daemon=True)
    worker.start()
    try:
        require(send("start",0,"no")==400,"operator confirmation")
        require(send("start",0,ref="stale")["reason"]=="expired_report","stale id")
        a=send("start",0)
        require(a["total"]==1 and not a.get("summary"),"start")
        require(send(a["next"],None)["reason"]=="duplicate_view","repeated click")
        b=send(a["next"],1)
        require(b["total"]==2 and not b.get("summary"),"second")
        require(send(a["next"],2)["reason"]=="expired_series","rotated token")
        c=send(b["next"],2)
        require(c["total"]==3 and c["summary"]["ok"] and not c["next"] and
                desk.series is None and "xyz" not in c["summary"],"summary is not a pose")
        require(send(b["next"],2)["reason"]=="expired_series","after completion")
        t=send("start",0)
        desk.start("clear")
        require(desk.series is None and send(t["next"],1)["reason"]=="expired_series","clear")
        print("PASS confirmed HTTP requests, stale, duplicate, reset and completion")
    finally:
        web.shutdown()
        web.server_close()
        worker.join()
        desk.close()


def guards(samples):
    a,b,_=samples
    step=repeated.Series.add
    state,receipt=step(None,"start",a,9,0.)
    args=(state,receipt["next"])
    rejects(step,*args,b,9,181.)
    rejects(step,*args,b,10,1.)
    rejects(step,*args,a,9,5.)
    rejects(step,state,"stale",b,9,1.)
    for change in (dict(live=True),dict(outcome="surface"),dict(origin="development"),
            dict(mode="first"),dict(evidence=dict(route="joint")),
            dict(box=dict(b["box"],method="two_poses")),
            dict(cam=dict(b["cam"],cx=b["cam"]["cx"]+1.))):
        rejects(step,*args,dict(b,**change),9,4.)
    for change in (dict(cal=6),dict(epoch=98),dict(generation=25)):
        c=copy.deepcopy(b)
        for f in c["frames"]:f.update(change)
        rejects(step,*args,c,9,2.)
    rejects(step,*args,report(1,b["box"],b["cam"],0xfffffff5),9,2.)
    print("PASS exposure, stream and geometry guards")


def main():
    items=hist.fetch(hist.TRIPLES,hist.TRIPLE_SHA,hist.STATS,hist.STATS_SHA)[0]["items"]
    plain=hist.base.records()[1]
    _,cam,_,_=station()
    def make(r):
        return [report(i,plain[k[:7]][0]["review"],cam,0xfffffff0+i*34)
                for i,k in enumerate(r["keys"])]
    group=make(next(row for row in items if row["ok"]))
    guards(group)
    protocol(group)
    hits=seen=0
    for r in items:
        if r["reason"]=="missing_model":continue
        state=None
        token="start"
        for i,u in enumerate(make(r)):
            state,value=repeated.Series.add(state,token,u,9,float(i))
            token=value["next"]
        result=value["summary"]
        require(state is None and result["ok"]==r["ok"] and result["reason"]==r["reason"],"policy mismatch")
        require(result.get("median_mm")==r.get("median_mm") and
                result.get("median_volume_cm3")==r.get("median_volume_cm3"),"summary mismatch")
        seen+=1
        hits+=int(result["ok"])
    require(seen==969 and hits==34,"coverage")
    print("PASS",seen,hits)


if __name__=="__main__":main()
