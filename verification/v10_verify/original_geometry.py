"""Preserve original optical support records for a competing measurement.

Use the previous signed VGA computations, without reading a label in the
estimator. Higher-resolution results are recomputed on the same pixels.
"""
import sys,json,time
from train_io import ROOT,SIM,catalog,require,Path,get,store,sha,np
from texture_transfer import sources,signature
from baseline import read
from paired_modes import pairs
from position_fit_v10 import first_measurement
from contest_record_v9 import dump
from contest_geometry_v9 import box_pose

def pins():
    return dict(signature(),source_reader=sha(Path(__file__)),prior=sha(SIM/"v9_baseline.json"),
                prior_matrix=sha(SIM/"modes_a.json"),transfer_trials=sha(SIM/"texture_transfer_a.json"))

def repeated():
    earlier=get(SIM/"modes_a.json")["entries"]
    for name,h,(l,r,q,c),cam in pairs():
        e=earlier[name]
        require(h==e["sha"],"different matrix")
        yield "matrix",name,cam,q.shape,e["result"].get("initial"),first_measurement((l,r),q,c,cam)
    past=get(SIM/"texture_transfer_a.json")["data"]
    for row,(group,i,src,cam,fields) in zip(past,sources(),strict=True):
        require((row["group"],row["i"],row["input"])==(group,i,sha(src)),"different input")
        with np.load(src,allow_pickle=False) as a:
            l,r,q,c=(a[k] for k in ("left","right",*fields))
        yield group,str(i),cam,q.shape,row["prediction"].get("initial"),first_measurement((l,r),q,c,cam)

def prior():
    from optical_trial import BASE,checked_bank
    bank={a["sha256"]:(root/n,a) for f in BASE for root,m in [checked_bank(f)] for n,a in m["files"].items()}
    baseline=read()
    inputs,_=catalog()
    for k,e in inputs.items():
        ref=baseline[k]
        p,a=bank[ref["sealed"]]
        r=get(p)
        require(sha(p)==ref["sealed"] and r["input"]==e["raw"] and r["camera"]==e["cal"],"changed archive")
        initial=[ref["initial"][t] for t in ("L_mm","W_mm","H_mm")] if ref["initial"] else None
        yield "vga",k,e["cal"],(480,640),initial,r["trace"].get("first",{})

def run():
    start=pins()
    t=time.perf_counter()
    data={}
    for seq in (prior(),repeated()):
        for group,k,cam,size,initial,current in seq:
            fields={}
            if current.get("valid"):
                dims=[current[n] for n in ("L_mm","W_mm","H_mm")]
                require(initial and np.allclose(initial,dims,atol=1.e-6,rtol=1.e-8),"old measurement mismatch")
                fields=json.loads(dump(current))
            else:require(initial is None,"lost numeric")
            sub=data.setdefault(group,{})
            require(k not in sub,"duplicate")
            sub[k]=dict(cal=cam,size=size,prior=fields)
            if len(sub)%20==0:print(group,len(sub),round(time.perf_counter()-t,2),flush=True)
    require(pins()==start and sum(map(len,data.values()))==892,"missing measurements")
    return dict(train_only=True,physical=False,sources=start,data=data)
if __name__=="__main__":print(store(SIM/"original_geometry_a.json",run(),True))

