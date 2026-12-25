"""Ablate a local desk radiance term on identical geometry and pixel inputs."""
from train_io import image,catalog,require,sha,store,ROOT,INPUT_SHA,SIM,get,Path
from pose_trial import code
from seed_bank import read
from local_radiance_v10 import fit,FAIL
from collections import Counter
from time import perf_counter
import sys

def code_hashes():
    files=[Path(__file__),SIM/"seeds_a.json",SIM/"pose_a.json"]+[
        ROOT/f"software/host_pc/{a}_v9.py" for a in ("visible_faces","mixed_panel","panel_pose")]
    files.append(ROOT/"software/host_pc/local_radiance_v10.py")
    return {**code(),**{p.name:sha(p) for p in files}}

def proposals():
    outlines=read(SIM/"seeds_a.json")
    old=get(SIM/"pose_a.json")
    require(code()==old["sources"],"changed inputs")
    for k in map(str,range(len(outlines))):
        s={}
        if "seed" in old["data"][k]:s["observed"]=old["data"][k]["seed"]
        if "start" in outlines[k]:s["outline"]=outlines[k]
        yield k,s
def run(label,enable):
    start=perf_counter()
    inputs,_=catalog()
    pinned=code_hashes()
    files={}
    for k,options in proposals():
        item=inputs[k]
        val={}
        files[k]=val
        if options:
            pair=image(item["raw"])[:2]
            for name,seed in options.items():
                try:
                    p,diag=fit(pair,seed,background=enable)
                    val[name]=dict(q=p.tolist(),stats=diag)
                except FAIL as e:val[name]=dict(reason=str(e) or type(e).__name__)
        if len(files)%25==0:print(len(files),round(perf_counter()-start,1),flush=True)
    require(code_hashes()==pinned,"changed during run")
    result=dict(inputs=INPUT_SHA,sources=pinned,train_only=True,physical=False,data=files,local=enable)
    print(store(SIM/(label+".json"),result,True))
    for tag in ("observed","outline"):print(tag,Counter(r[tag].get("reason","ok") for r in files.values() if tag in r))
if __name__=="__main__":
    for lab in sys.argv[1:]:
        require(lab in ("radiance_a","radiance_b"),"experiment id")
        run(lab,lab=="radiance_a")
