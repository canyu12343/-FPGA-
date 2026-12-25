"""Compare whole poses on cached TRAIN diagnostics with no reference input."""
import sys,json
from train_io import ROOT,SIM,Path,get,store,require,sha
from original_geometry import pins
from refit_trial import pin
from guarded_shape_v10 import screen
from contest_record_v9 import dump

TAGS = ("matrix","vga","photo","texture","pre","post")
def signature():
    src = [Path(__file__), ROOT/"software/host_pc/guarded_shape_v10.py", ROOT/"software/host_pc/lazy_geometry_v10.py",
           SIM/"original_geometry_a.json", SIM/"refit_matrix_a.json", SIM/"refit_vga_a.json"]
    return {**pins(), **{p.name:sha(p) for p in src}}

def results():
    prior = get(SIM/"original_geometry_a.json")
    require(prior["train_only"] and not prior["physical"] and prior["sources"]==pins(),"unbound priors")
    ref = prior["data"]
    for tag in ("matrix","vga"):
        shape = get(SIM/f"policy_{tag}_a.json")["data"]
        p = get(SIM/f"refit_{tag}_a.json")
        require(p["train_only"] and not p["physical"] and p["sources"]==pin(tag),"unbound resampling")
        for k,v in p["data"].items():yield tag,k,v,shape[k],ref[tag][k]
    for item in get(SIM/"texture_transfer_a.json")["data"]:
        g,k = item["group"],str(item["i"])
        x = item["prediction"]
        yield g,k,x["position"],x["shape"],ref[g][k]

def run():
    sources = signature()
    data = {g:{} for g in TAGS}
    for g,k,p,h,r in results():
        prior = r["prior"]
        result = screen(p,h,prior,r["cal"],r["size"])
        if h["state"]=="v9_retained": require(h==result,"changed release")
        require((h["state"]=="v9_retained")==("station" in result) and not result["field_verified"]
                and k not in data[g],"unsafe promotion")
        data[g][k] = json.loads(dump(result))
    require([len(data[g]) for g in TAGS]==[160,572,40,40,40,40] and sources==signature(),"incomplete comparison")
    return dict(sources=sources,train_only=True,physical=False,data=data)

if __name__=="__main__":print(store(SIM/"guarded_a.json",run(),True))
