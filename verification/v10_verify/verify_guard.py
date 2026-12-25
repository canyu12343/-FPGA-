"""Full TRAIN replay of fast review from left/right/Q6/conf, with no labels."""
from train_io import ROOT, SIM, Path, require, store, sha, stamp, get, np
from guard_trial import signature, results, TAGS
from guarded_shape_v10 import review
from texture_transfer import sources
from rebuild_v10 import projection, compare, reconstruct, inputs, layers, NMIN, dump, hashes
from mesh_topology_v10 import build
from sampled_mesh_v10 import encode
from time import perf_counter
import sys,json,hashlib

def pins():
    return dict(signature(),vga=hashes("vga"),matrix=hashes("matrix"),
                code=sha(Path(__file__)),topology=sha(ROOT/"software/host_pc/mesh_topology_v10.py"),
                reference=sha(SIM/"guarded_a.json"))

def cases(part):
    if part in ("matrix","vga"):
        for k,h,s,cam in inputs(part):yield part,k,h,s,cam
    else:
        require(part=="optical","unknown TRAIN suite")
        for group,i,path,cam,fields in sources():
            with np.load(path,allow_pickle=False) as x:
                planes=tuple(x[n] for n in ("left","right",*fields))
            yield group,str(i),sha(path),planes,cam

def comparable(shape):
    if shape["state"]=="v9_retained":
        return dict(shape,station=dict(dimensions_mm=shape["station"]["dimensions_mm"]))
    return shape

def dep(x):
    return hashlib.sha256(x).hexdigest()

def run(part):
    start=pins()
    expected=get(SIM/"guarded_a.json")
    require(expected["sources"]==signature() and expected["train_only"] and not expected["physical"],"guard provenance")
    positions={(g,k):p for g,k,p,_,_ in results()}
    rows=[]
    err=[]
    n=572 if part=="vga" else 160
    clock=perf_counter()
    for g,k,src,samples,cam in cases(part):
        for a in samples:a.flags.writeable=False
        t=perf_counter()
        p,s,rec=review(*samples,cam)
        m=projection(p,rec)
        reviewed_ms=round(1000.*(perf_counter()-t),3)
        v,w,_=reconstruct(samples,cam,p,rec)
        good=layers(v,p,rec)["strict"] if w is not None else np.zeros(len(v),bool)
        if good.sum()<NMIN:good=np.zeros(len(v),bool)
        ids=build(v[good],samples[0].shape,m,min_cos=2.**-.5)
        total_ms=round(1000.*(perf_counter()-t),3)
        if w is not None:
            require(np.allclose(w@v["xyz"].astype(float),p["position"]["xyz_mm"],atol=1.e-5,rtol=8.e-8),"new centroid")
        pack=json.loads(dump(dict(position=p,shape=comparable(s))))
        for key,val in (("position",positions[g,k]),("shape",comparable(expected["data"][g][k]))):
            why=compare(pack[key],val,key)
            if why:
                err.append([g,k,why])
                print("DIFF",g,k,why,flush=True)
        row=dict(tag=g,i=k,source=src,ms=reviewed_ms,total_ms=total_ms,model=json.loads(dump(m)),
                 raw=dep(b"".join(a.tobytes(order="C") for a in samples)),points=len(v),
                 vertices=dep(v.tobytes()),weights=dep(w.tobytes()) if w is not None else None,
                 strict=int(good.sum()),mask=dep(good.tobytes()),faces=len(ids),
                 ply=dep(encode(v[good],ids)),solution=dep(dump(pack).encode()))
        rows.append(row)
        if len(rows)%10==0:print(part,len(rows),round(perf_counter()-clock,2),len(err),flush=True)
    require(len(rows)==n and len({(r["tag"],r["i"]) for r in rows})==n and start==pins(),"different population")
    med=np.percentile([r["total_ms"] for r in rows],[50,90,99]).tolist()
    result=dict(sources=start,train_only=True,physical=False,errors=err,rows=rows,part=part,ms=med)
    path=SIM/f"verified_{part}_{stamp()}.json"
    print(path,store(path,result),med,flush=True)
    require(not err,"inconsistent position/shape")

if __name__=="__main__":
    for part in sys.argv[1:]:run(part)
