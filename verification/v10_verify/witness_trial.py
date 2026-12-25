"""TRAIN controls for missed objects and flat prints. No labels in prediction."""
from band_outline_trial import read,pin
from train_io import ROOT,Path,SIM,sha,INPUT_SHA,store,get,catalog,image,require,np
from relief_witness_v10 import compare,FAIL
from time import perf_counter
from stereo_location_v10 import distributed
def inputs_hash():
    p=[Path(__file__),ROOT/"software/host_pc/parallax_field_v9.py",ROOT/"software/host_pc/relief_witness_v10.py",
       SIM/"position_c.json",SIM/"band_outline_a.json"]
    return {**pin(),**{x.name:sha(x) for x in p}}
def run():
    begin=perf_counter()
    start=inputs_hash()
    data=read()
    inputs,_=catalog()
    base=get(SIM/"position_c.json")["data"]
    out={}
    for k,it in data.items():
        reply={}
        out[k]=reply
        if base[k]["guard"]["found"] or "seed" not in it:continue
        arrays=image(inputs[k]["raw"])
        for name in ("start","outer","profile"):
            step=it.get(name,{})
            if "position" not in step or not distributed(step):continue
            try:
                blur=it.get(name+"_fit",{}).get("blur",1.)
                reply[name]=compare(arrays,it["seed"],np.array(it["poses"][name]),blur)
            except FAIL as err:reply[name]=dict(reason=str(err) or type(err).__name__)
        if len(out)%25==0:print(len(out),round(perf_counter()-begin,1),flush=True)
    require(start==inputs_hash() and len(out)==572,"unverified run")
    return dict(sha=INPUT_SHA,train_only=True,physical=False,sources=start,data=out)
if __name__=="__main__":print(store(SIM/"witness_a.json",run(),True))
