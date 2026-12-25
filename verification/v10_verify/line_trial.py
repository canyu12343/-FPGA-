"""Independent image-strip ablation on complete development recordings."""
from train_io import ROOT,Path,sha,get,SIM,store,require,stamp
from policy_trial import load_bank,frozen
from stereo_material import inputs
from geometry_v10.line_bundle import study
from contest_record_v9 import dump
import sys,time,json

def pins(tag):
    src=[Path(__file__),ROOT/"software/host_pc/geometry_v10/line_bundle.py",ROOT/"software/host_pc/edge_profile_v10.py"]
    return dict(frozen(tag),line={p.name:sha(p) for p in src})

def run(tag):
    start=pins(tag)
    bank=load_bank(tag)
    t=time.perf_counter()
    data={}
    for k,h,a,cam in inputs(tag):
        batch={key:study(a[:2],a[2],a[3],item["seed"]) for key,item in bank[k].items()}
        data[k]=dict(digest=h,fits=json.loads(dump(batch)))
        if len(data)%10==0:print(tag,len(data),round(time.perf_counter()-t,1),flush=True)
    require(pins(tag)==start and data.keys()==bank.keys(),"unverified experiment")
    f=SIM/f"line_{tag}_{stamp()}.json"
    print(f,store(f,dict(basis=start,rows=data,tag=tag,train_only=True,physical=False)))

if __name__=="__main__":
    for tag in sys.argv[1:]:
        require(tag in ("matrix","vga"),"TRAIN only")
        run(tag)
