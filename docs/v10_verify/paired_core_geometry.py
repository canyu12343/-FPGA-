"""Paired TRAIN reference. Same geometry code as RTL, already archived Q6."""
from rtl_geometry_v10 import (Path,inspect,sources,SIM,stamp,sha,store,get,np,sys,require,re)
from paired_modes import pairs,DESIGN,INPUTS

def run():
    folder=SIM/("paired_reference_"+stamp())
    folder.mkdir()
    print(folder,flush=True)
    before=sources()
    rows={}
    for k,h,samples,cam in pairs():
        if samples[0].shape!=(720,1280):continue
        info,arrays,runtime=inspect(samples,cam)
        p=folder/f"mesh_{len(rows)+1:03d}.npz"
        with p.open("xb") as f:np.savez(f,**arrays)
        rows[k]=dict(seq=len(rows)+1,source=h,geometry=info,arrays=sha(p),ms=runtime)
        if len(rows)%10==0:print(len(rows),flush=True)
    require(before==sources() and len(rows)==80,"solver or population changed")
    print(store(folder/"index.json",dict(sources=before,solver=sha(Path(__file__)),design=DESIGN,inputs=INPUTS,
                                        train_only=True,physical=False,rows=rows)),flush=True)

def load_reference(name):
    require(re.fullmatch(r"paired_reference_\d{8}_\d{6}_\d{6}",name),"bad reference")
    folder=SIM/name
    ref=get(folder/"index.json")
    require(ref["sources"]==sources() and ref["solver"]==sha(Path(__file__)) and ref["design"]==DESIGN and
            ref["inputs"]==INPUTS and ref["train_only"] and not ref["physical"] and len(ref["rows"])==80,"stale reference")
    return folder,ref["rows"]
if __name__=="__main__":run()
