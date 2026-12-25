"""Frozen TRAIN pairs. Feed a single frame, then independently reconstruct
the reported Q6 selection and centroid after timing.
"""
from train_io import ROOT,SIM,Path,np,require,store,sha,get,catalog,stamp
from stereo_material import inputs
from guard_trial import signature
from geometry_v10.preview import measured,decide,check_planes,camera_ok
from silhouette_seed_v10 import unpack
from sampled_mesh_v10 import observed,verify_measurements
from rebuild_v10 import compare
from contest_record_v9 import dump
from time import perf_counter
import sys,json,hashlib

def digest(a):return hashlib.sha256(b"".join(t.tobytes(order="C") for t in a)).hexdigest()
def pins():
    paths=[ROOT/"software/host_pc/geometry_v10/preview.py",Path(__file__),ROOT/"software/host_pc/area_center_v9.py",
           ROOT/"software/host_pc/surface_compete_v9.py",ROOT/"software/host_pc/tangent_cuboid_v9.py"]
    return dict(signature(),preview={p.name:sha(p) for p in paths})

def predictions(tag):
    previous=(catalog()[0] if tag=="vga" else get(SIM/"modes_a.json")["entries"])
    for k,h,s,cam in inputs(tag):
        original=previous[k]["loc"] if tag=="vga" else previous[k]["result"]["old"]
        pair=s[0],s[1]
        q,c=s[2:]
        before=digest(s)
        start=perf_counter()
        camera_ok(cam)
        check_planes(pair,q,c)
        loc=measured(q,c,cam,pair)
        mid=perf_counter()
        now=decide(loc,pair,q,c,cam)
        end=perf_counter()
        loc.pop("ms",None)
        answer=json.loads(dump(now))
        err=compare(json.loads(dump(loc)),original)
        require(not err,"reference changed "+k+" "+err)
        proof=None
        if now["route"]=="resampled":
            m=now["model"]
            v,w,_=observed(s,unpack(m["table"]),np.array(m["pose"]),m["sigma"],now["position"])
            verify_measurements(v,s[0],q,c,cam)
            proof=digest((v,w))
        require(not answer["field_verified"] and original["found"]==now["found"] and digest(s)==before,
                "unexpected output")
        yield k,dict(old=original,pred=answer,proof=proof,input_sha=h,
                     cost_ms=[round(1000.*t,4) for t in (mid-start,end-mid,end-start)])

def run(tag):
    t=perf_counter()
    source=pins()
    records={}
    for k,row in predictions(tag):
        records[k]=row
        if len(records)%40==0:print(tag,len(records),round(perf_counter()-t,2),flush=True)
    require(source==pins() and len(records)==(572 if tag=="vga" else 160),"invalid population")
    path=SIM/f"preview_{tag}_{stamp()}.json"
    obj=dict(train_only=True,physical=False,tag=tag,sources=source,records=records)
    print(path,store(path,obj),np.percentile([r["cost_ms"] for r in records.values()],[50,90],axis=0),flush=True)
if __name__=="__main__":
    for a in sys.argv[1:]:
        require(a in ("vga","matrix"),"unknown suite")
        run(a)
