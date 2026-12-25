"""Independent same-frame evidence plus short-lived consistency. Never coast."""
from collections import deque
import math
from . import cargo_edges, cadence


def compare(old,new):
    a,b=old["component"],new["component"]
    if abs(a["middle_z_mm"]/b["middle_z_mm"]-1.)>.10:return False
    if abs(old["floor"]["height_mm"]/new["floor"]["height_mm"]-1.)>.05:return False
    u,v,U,V=a["window"]
    x,y,X,Y=b["window"]
    overlap=max(0,min(U,X)-max(x,u)+1)*max(0,min(V,Y)-max(v,y)+1)
    union=(U-u+1)*(V-v+1)+(X-x+1)*(Y-y+1)-overlap
    delta=math.dist(old["pixel"],new["pixel"])
    return union>0 and overlap>.40*union and delta<.25*math.hypot(U-u+1,V-v+1)


class Support:
    def __init__(self):
        self.last=None
        self.previous=deque(maxlen=4)

    def reset(self):
        self.previous.clear()
        self.last=None

    def witness(self,report,data,cam,frame,tick,key,*,kind=30):
        key=(key,kind)
        if self.last is not None:
            prev,stamp,owner=self.last
            df=(int(frame)-prev)&0xffffffff
            dt=(int(tick)-stamp)&0xffffffffffffffff
            if owner!=key or not (1<=df<=2 and cadence.interval(dt,df,kind,.024,.045)):
                self.reset()
        self.last=int(frame),int(tick),key
        old=None
        if report.get("available"):
            try:edges=cargo_edges.proof(data,cam,report)
            except ValueError:edges=[]
            report=dict(report,edges=edges)
            old=dict(frame=int(frame),tick=int(tick),component=report["component"],
                     floor=report["floor"],pixel=report["pixel"],sides=len(edges))
            agree=[o for o in self.previous if o and
                   0<((frame-o["frame"])&0xffffffff)<=4 and compare(o,old)]
            report.update(votes=1+len(agree),optical_votes=int(bool(edges))+
                    sum(o["sides"]>0 for o in agree))
        self.previous.append(old)
        return report


def release(r):
    if not r.get("available"):return ()
    out=["proposal"]
    sides=len(r["edges"])
    if sides:out.append("outline")
    if sides==2:out.append("paired")
    if r["votes"]>=3:
        out.append("stable")
        if sides and r["optical_votes"]>=2:out.append("confirmed")
        if sides==2 and r["optical_votes"]>=2:out.append("conservative")
    return out
