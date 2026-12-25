"""Bind only the measured four planes, rig intrinsics and empty reference.

The pose evaluator lives outside this reader. No CAD file or analytic object
disparity is reachable through this API. Intended for the isolated TRAIN set.
"""
from train_io import ROOT,OUT,Path,SIM,require,np,cv2,get,sha,stamp,store,sys,dump
from rtl_replay_check import pixels
from geometry_v10.empty_support import seed,FAIL,match_blank
import time,json,hashlib,collections,re
RIG="rtl_pairs_20261221_140039_092"
BLANK={"bgtrain_20261221_202508_440304":"27c9963d99d3fe51d573422d7d1631ea18527bdfc06cd267af463af96b7a35d0",
       "bgtrain_20261221_202630_579747":"be0f726c19ca8aa543f5b52a650123e9959cd24541c642bee1c468f2c0d516a6"}
def empty(n):
    require(n in BLANK,"unknown reference")
    d=SIM/n
    s=d/"summary.json"
    require(d.resolve()==d and sha(s)==BLANK[n],"empty inputs changed")
    m=get(s)
    require(m["source"]=="Parcel3D_train_only" and not m["physical"] and
            m["solver_free"] and m["views"]==8 and len(m["assets"])==80,"profile")
    return d,m
def load_ref(d,m,j,shape):
    key=f"empty_{j:03d}.bin"
    p=d/key
    raw=p.read_bytes()
    require(p.resolve()==p and hashlib.sha256(raw).hexdigest()==m["assets"][key],"empty file changed")
    a=np.frombuffer(raw,"<u2").reshape((2,*shape)).astype("f")/m["views"]
    a.flags.writeable=False
    return tuple(a)
def cases(n,wrong=False):
    d,m=empty(n)
    path=SIM/RIG
    ref=get(OUT/(RIG+".json"))
    f=path/"index.json"
    require(path.resolve()==path and ref["train_only"] and not ref["physical"] and
          ref["manifest"]==sha(f) and len(ref["samples"])==84,"wrong Q6 set")
    idx=get(f)
    require(idx["train_only"] and not idx["physical"],"physical input")
    for i,(s,r) in enumerate(zip(idx["rows"][:80],ref["samples"][:80])):
        j=i+1
        tag=s["key"]
        require(j==s["frame"]==r["seq"] and re.fullmatch(r"(white|carton)_\d{3}\.npz",tag),"sequence")
        pose=int(tag[-7:-4])
        require(0<=pose<80 and pose%8>=4,"control camera")
        p=path/f"depth_{j:03d}.bin"
        raw=p.read_bytes()
        require(p.resolve()==p and hashlib.sha256(raw).hexdigest()==r["sha"],"hardware replay drift")
        planes=pixels(raw)[:4]
        cam=s["cam"]
        require(set(cam)=={"fx","fy","cx","cy","baseline_mm","d_cx"},"camera keys")
        blank=load_ref(d,m,(pose+8)%80 if wrong else pose,planes[0].shape)
        yield j,tag,planes,cam,blank,r["sha"]

def main(n):
    rows=[]
    start=time.perf_counter()
    for j,key,(l,r,q,c),cam,blank,src in cases(n):
        try:
            z,_=seed((l,r),q,c,cam,blank)
            row=dict(ok=True,seed=z)
        except FAIL as exc:row=dict(ok=False,error=str(exc))
        rows.append(dict(row,seq=j,source=src))
        if j%20==0:print(j,collections.Counter(x.get("error","ok") for x in rows),time.perf_counter()-start,flush=True)
    p=OUT/("empty_seed_"+stamp()+".json")
    print(p.name,store(p,dict(train_only=True,physical=False,background=n,rig=RIG,rows=rows,
           source=sha(Path(__file__)),engine=sha(ROOT/"software/host_pc/geometry_v10/empty_support.py"))))
if __name__=="__main__":main(sys.argv[1])
