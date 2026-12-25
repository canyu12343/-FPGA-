"""Stereo radiometric profiles, paired with and without inner seams."""
from train_io import ROOT,Path,sha,get,SIM,store,require,stamp,np
from policy_trial import load_bank,frozen
from stereo_material import inputs
from geometry_v10.profiled_panels import refine
from contest_record_v9 import dump
import sys,time,json,re

def pin(tag):
    files=[Path(__file__),ROOT/"software/host_pc/geometry_v10/profiled_panels.py",
           ROOT/"software/host_pc/outline_statistics_v9.py",ROOT/"software/host_pc/panel_pose_v9.py",
           ROOT/"software/host_pc/mixed_panel_v9.py",ROOT/"software/host_pc/visible_faces_v9.py"]
    return dict(frozen(tag),radiometric={p.name:sha(p) for p in files})

def compare(arr,bank):
    return {s:{method:refine(arr,x["seed"],x["result"],use)
                  for method,use in (("rims",False),("strips",True))} for s,x in bank.items()}

def read(name):
    m=re.fullmatch(r"strips_(matrix|vga)_\d{8}_\d{6}_\d{6}",name)
    require(m,"invalid identifier")
    tag=m[1]
    f=SIM/(name+".json")
    r=get(f)
    require(tag==r["tag"] and not r["physical"] and r["train_only"] and pin(tag)==r["basis"],"changed source")
    return tag,r["rows"],load_bank(tag),f

def run(tag):
    start=pin(tag)
    bank=load_bank(tag)
    t=time.perf_counter()
    data={}
    for k,h,a,cam in inputs(tag):
        entry=compare(a,bank[k])
        data[k]=dict(digest=h,fits=json.loads(dump(entry)))
        if len(data)%10==0:print(tag,len(data),round(time.perf_counter()-t,1),flush=True)
    require(start==pin(tag) and data.keys()==bank.keys(),"partial study")
    f=SIM/f"strips_{tag}_{stamp()}.json"
    print(f,store(f,dict(basis=start,tag=tag,rows=data,train_only=True,physical=False)),flush=True)

if __name__=="__main__":
    for group in sys.argv[1:]:
        require(group in ("matrix","vga"),"train only")
        run(group)
