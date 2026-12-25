"""Offline decision on pinned predictions, with no truth access in the solver."""
from train_io import Path,ROOT,SIM,catalog,require,sha,store,get,INPUT_SHA
from bundle_trial import deps
from paired_modes import roster,pin
from shape_policy_v10 import decide
from contest_record_v9 import dump
from cuboid_trial import pins
import json,sys

def records(tag):
    if tag=="vga":
        pos=get(SIM/"position_c.json")["data"]
        shapes=get(SIM/"cuboid_a.json")
        require(shapes["sources"]==pins(),"stale baseline")
        inputs,_=catalog()
        for k,v in inputs.items():
            require(pos[k]["raw"]==v["raw"],"stale raw")
            yield k,v["cal"],(480,640),pos[k]["guard"],shapes["data"][k]
    elif tag=="matrix":
        base=get(SIM/"modes_a.json")
        require(base["sources"]==pin(),"stale matrix")
        for v in roster():
            row=base["entries"][v["file"]]
            require(row["sha"]==v["sha256"],"stale camera")
            a=row["result"]
            yield v["file"],v["cam"],tuple(row["shape"]),a["position"],a["shape"]
    else:raise ValueError("invalid population")

def frozen(tag):
    files=[Path(__file__),SIM/f"bundle_{tag}_a.json",SIM/"cuboid_a.json",ROOT/"software/host_pc/shape_policy_v10.py"]
    return {**pins(),**deps(),**{p.name:sha(p) for p in files}}

def load_bank(tag):
    data=get(SIM/f"bundle_{tag}_a.json")
    require(data["mode"]==tag and data["train_only"] and not data["physical"] and data["sources"]==deps(),
            "not a pinned development file")
    return data["data"]

def generate(tag,bank,rule=decide):
    out={}
    for k,cam,size,pos,older in records(tag):
        old=older.get("station",{})
        cur=rule(pos,old,cam,size,bank[k])
        require(not cur["field_verified"] and (not old or cur["station"]==old),"release violation")
        out[k]=json.loads(dump(cur))
    require(len(out)==len(bank)==(160 if tag=="matrix" else 572),"missed observation")
    return out
def run(tag):
    ref=frozen(tag)
    data=generate(tag,load_bank(tag))
    require(ref==frozen(tag),"changed dependencies")
    return dict(sources=ref,tag=tag,train_only=True,physical=False,data=data)
if __name__=="__main__":
    for tag in sys.argv[1:]:
        require(tag in ("matrix","vga"),"unsupported trial")
        print(store(SIM/f"policy_{tag}_a.json",run(tag),True))
