"""Analytic visible-surface evaluation after sealing all current-frame estimates."""
from position_trial import versions,folder,Path,get,store,np,require,sha,argparse
from range_stream import generated,fixture,recipe
from burst_stream import recipe as noisy
from admission_score import iou,LEVELS
from desk_score import evaluate


def reference(world,cam):
    C,size,M,down,height,empty=world
    if empty:return None
    corners=C+(np.array([[i,j,k] for i in (-1,1) for j in (-1,1) for k in (-1,1)])*size*.5)@M.T
    f,g,cx,cy=[cam[k] for k in ("fx","fy","cx","cy")]
    uv=corners[:,:2]/corners[:,2:]*[f,g]+[cx,cy]
    bb=np.r_[uv.min(0),uv.max(0)]
    x0,y0=np.maximum(0,np.floor(bb[:2])).astype(int)
    x1,y1=np.minimum([640,480],1+np.floor(bb[2:])).astype(int)
    y,x=np.mgrid[y0:y1,x0:x1]
    ray=np.stack(((x-cx)/f,(y-cy)/g,np.ones_like(x)),axis=-1)
    b=ray@M
    b=np.where(abs(b)<1.e-10,1.e-10,b)
    first=(C@M-size*.5)/b
    end=(C@M+size*.5)/b
    z=np.minimum(first,end).max(axis=-1)
    mask=(z>0)&(z<=np.maximum(first,end).min(axis=-1))
    require(mask.sum()>0,"no visible analytic surface")
    centroid=(ray[mask]*z[mask,None]).mean(0)
    return bb,centroid


def record(k,v,ref,dist,cut):
    b=v["surface"]
    x=dict(mode=k,z=dist,cut=cut,ms=v["ms"],reason=v["reason"],found=b["found"],hit=False)
    if ref and b["found"]:
        overlap=iou(b["roi"],ref[0])
        x.update(hit=overlap>=.5,iou=overlap,mm=float(np.linalg.norm(np.array(b["xyz"])-ref[1])))
    return x


def run(series,label):
    require(label.isalnum() and series.startswith(("Range","Burst")),"name")
    root=folder(series)
    src=root/("locate_"+label+".json")
    a=get(src)
    lock=versions()
    is_range=series.startswith("Range")
    require(lock==a["source"] and a["synthetic"] and len(a["records"])==(8 if is_range else 48),"source")
    methods=("front","checked","local","full")
    results={k:[] for k in methods+("chain","hw")}
    for i,v in enumerate(a["records"]):
        g=root/("group_%02d"%i)
        path=g/"summary.json"
        require(v["source"]==sha(path),"source hash")
        truth=recipe(i) if is_range else noisy(i)
        for row,frame,(tag,kind,args) in zip(v["records"],get(path)["frames"],truth,strict=True):
            require(row["frame"]["crc"]==frame["crc"] and row["frame"]["id"]==frame["seq"],"input")
            cut=tag=="cut"
            with generated(tag,args) as name:world=fixture.parameters(None,name)
            ref=reference(world,a["cam"]) if not cut else None
            z=args[3] if ref else None
            cur={k:record(k,row["out"][k],ref,z,cut) for k in methods}
            primary=cur["front"]
            cur["chain"]=dict(primary if primary["found"] else cur["full"],
                          ms=primary["ms"]+(0. if primary["found"] else cur["full"]["ms"]))
            hw=row["proposal"]
            cur["hw"]=dict(found=bool(hw),hit=bool(ref and hw and
                iou([hw[k] for k in ("x0","y0","x1","y1")],ref[0])>=.5),reason="proposal",cut=cut,z=z,ms=0.)
            for k,s in cur.items():results[k].append(s)
    summary={}
    for k,entries in results.items():
        pos=evaluate([e for e in entries if e["z"]])
        neg=evaluate([e for e in entries if not e["z"] and not e["cut"]])
        partial=evaluate([e for e in entries if e["cut"]])
        dist={str(z):evaluate([e for e in entries if e["z"]==z]) for z in LEVELS}
        print(k,pos["hit"],pos["found"],"/",pos["cases"],[x["hit"] for x in dist.values()],
          neg["found"],"/",neg["cases"],partial["found"],"/",partial["cases"],pos["matching_position_mm"],
          pos["ms"])
        summary[k]=dict(all=pos,blank=neg,cut=partial,by_z=dist)
    print("SCORE",store(src.with_suffix(".scored.json"),dict(input=sha(src),scorer=sha(Path(__file__)),
             synthetic=True,metrics=summary,records=results),True))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("series")
    p.add_argument("label")
    a=p.parse_args()
    run(a.series,a.label)
