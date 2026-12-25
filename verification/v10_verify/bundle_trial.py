"""Run rigid stereo joint estimates on camera-only inputs. No test data."""
from train_io import ROOT,Path,SIM,sha,store,get,image,catalog,INPUT_SHA,require
from paired_modes import pin,pairs
from patch_trial import links
from face_bundle_v10 import supports,estimate
from position_fit_v10 import solve
from contest_record_v9 import dump
from radiance_trial import proposals
from time import perf_counter
import sys,json
def deps():
    return {**pin(),**links(),**{p.name:sha(p) for p in [Path(__file__),SIM/"modes_a.json",
            ROOT/"software/host_pc/face_bundle_v10.py",ROOT/"software/host_pc/rigid_stereo_fit_v9.py"]}}
def observed(mode):
    if mode=="matrix":
        base=get(SIM/"modes_a.json")
        require(base["sources"]==pin(),"different host")
        for name,fingerprint,images,cam in pairs():
            p,detail=solve(*images,cam)
            old=base["entries"][name]
            require(fingerprint==old["sha"] and p==old["result"]["position"],"changed position")
            yield name,images,cam,detail
    elif mode=="vga":
        base=get(SIM/"position_c.json")
        inputs,_=catalog()
        fitted=get(SIM/"v9_baseline.json")
        for k,s in proposals():
            # Cached seeds are traceable to the same raw frame. Reconstruct
            # the numeric solver's arguments, never a label or range.
            item=inputs[k]
            require(item["raw"]==base["data"][k]["raw"]==fitted["data"][k]["raw"],"different observation")
            rec=dict(options={n:dict(seed=t) for n,t in s.items()},location=item["loc"],
                     current=fitted["data"][k].get("initial") or dict(valid=False))
            yield k,image(item["raw"]),item["cal"],rec
    else:raise ValueError("unsupported input")

def run(mode):
    frozen=deps()
    start=perf_counter()
    out={}
    for name,samples,cam,detail in observed(mode):
        l,r,q,c=samples
        initial=supports((l,r),q,c,cam,detail)
        entry={k:dict(seed=h,result=estimate((l,r),q,c,h)) for k,h in initial.items()}
        out[name]=json.loads(dump(entry))
        if len(out)%10==0:print(len(out),round(perf_counter()-start,1),flush=True)
    require(len(out)==(160 if mode=="matrix" else 572) and deps()==frozen,"incomplete run")
    return dict(sources=frozen,mode=mode,train_only=True,physical=False,data=out)
if __name__=="__main__":
    for mode in sys.argv[1:]:
        require(mode in ("matrix","vga"),"no such mode")
        print(store(SIM/f"bundle_{mode}_a.json",run(mode),True))
