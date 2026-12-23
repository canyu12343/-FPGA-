"""Differential fixture. Compare two occlusion models at known projected contacts."""
import argparse
from collections import Counter
from unittest.mock import patch
import upright_contact as rig
from dev_pixels import cv2,np,require
from geometry_v11 import measure
from geometry_v11.studio import chart_contact,chart_sample,chart_search,chart_refresh
from geometry_v11.quality import cloud_profile as xyz


def abrupt(data,lo,hi,plane):
    q,c = data[2:]
    a,b,k=plane
    for dim in (0,1):
        other=1-dim
        l,h=lo[dim],hi[dim]
        s,t=lo[other],hi[other]
        pad=int(np.clip(.38*(h-l),18.,42.))
        axis=np.arange(max(0,int(l)-pad),min(q.shape[1-dim],int(h)+pad+1))
        ribs=np.rint(np.linspace(s+.2*(t-s),t-.2*(t-s),17)).astype(int)
        x,y=(axis[None,:],ribs[:,None]) if dim==0 else (ribs[:,None],axis[None,:])
        disp=q[y,x]/64.
        valid=((c[y,x]&18)==2)&(disp>=2.)&(disp<96.)
        pred=x*a+y*b+k
        ahead=valid&(disp-pred>np.maximum(1.,.083*pred))
        block=ahead[:,2:] & ahead[:,1:-1] & ahead[:,:-2]
        require(np.mean(block.sum(1)>=max(2.,.08*pad))<.36,"nearer_layer")


def evaluate():
    cv2.setNumThreads(1)
    counts=Counter()
    bad,details=[],[]
    for i in range(rig.TOTAL):
        s=rig.plan(i)
        kind=s["mode"]
        q,c,seed=rig.fixture(s)
        corners=rig.project(s)
        lo,hi=corners.min(0),corners.max(0)
        n=s["normal"]
        coeff=chart_search.coeff(rig.CAM,n,n@s["ctr"])
        if kind=="wall":continue
        for tag,op in (("abrupt",abrupt),("contact",chart_contact.layer_test)):
            try:op((None,None,q,c),lo,hi,coeff)
            except (ValueError,AssertionError) as exc:
                if str(exc) not in ("nearer_layer","truncated_field"):raise
                details.append((i,kind,tag,str(exc)))
                continue
            if i>=rig.N:bad.append((i,kind,tag))
            else:counts[tag]+=1
    print("direct",dict(counts),"controls accepted",bad,"new rejects",
          [a for a in details if a[0]<rig.N and a[2]=="contact"])
    require(not bad and counts["contact"]>=18 and counts["contact"]>counts["abrupt"],
            "contact discriminator")


def pipeline(trace=False):
    entries=Counter()
    negative=[]
    errors=[]
    for i in range(rig.TOTAL):
        s=rig.plan(i)
        q,c,seed=rig.fixture(s)
        eyes=rig.render_pair(s)
        data=(*eyes,q,c)
        wire=xyz.reference(q,c,xyz.coefficients(rig.CAM)).tobytes()
        proposal=chart_search.hypothesis(data,rig.CAM,seed)
        for method,op in (("abrupt",abrupt),("contact",chart_contact.layer_test)):
            with patch.object(chart_sample,"layer_test",op):
                face=point=None
                fail=[]
                if proposal.get("plane"):
                    try:
                        now=chart_refresh.refit(data,rig.CAM,proposal["plane"],seed)
                        face=chart_sample.confirm(data,rig.CAM,now)
                    except measure.NUMERIC as ex:fail.append(str(ex))
                if proposal.get("site"):
                    try:point=chart_sample.locate(data,rig.CAM,wire,proposal["site"])
                    except measure.NUMERIC as ex:fail.append(str(ex))
            if trace and method=="contact" and i<rig.N:
                edges=np.round(100.*(face["observed"]/s["wh"]-1.),1) if face else "-"
                print(i,proposal.get("method"),edges,bool(point),proposal["reasons"],fail)
            if i<rig.N:
                entries[method+"_face"]+=int(bool(face))
                entries[method+"_point"]+=int(bool(point))
                entries[method+"_any"]+=int(bool(face or point))
                if face and method=="contact":
                    errors.append(np.max(abs(face["observed"]/s["wh"]-1.)))
            elif face or point:negative.append((i,s["mode"],method,bool(face),bool(point)))
    print(dict(entries),"negative",negative,"max edge %",100.*max(errors,default=0.))
    require(entries["contact_any"]>=15 and not [i for i in negative if i[2]=="contact"] and
            max(errors,default=1.)<.04,"pipeline")
    print("PASS geometry")


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--all",action="store_true")
    p.add_argument("--trace",action="store_true")
    opts=p.parse_args()
    evaluate()
    if opts.all:pipeline(opts.trace)
