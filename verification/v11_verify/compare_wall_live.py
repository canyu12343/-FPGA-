"""Paired, on-demand technical comparison. No reference sizes or image output."""
import argparse
from carton_stats import current,check,require,HTTPConnection,stamp,RESULTS,store,time,np,quote,Counter
from facet_survey import cv2,Path,sha
from geometry_v11 import island_native as old,wall_native as votes,wall_route,roof_contract,visibility,return_gate,surface_hint,support_vote


def measure(v,elapsed):
    m=dict(reason=v["reason"],ms=elapsed,source=v.get("proposal"),engine=v.get("engine"))
    if v.get("guide"):
        hint=v["guide"]
        require(surface_hint.checked(hint) and hint["near"] and
                 not v.get("surface") and not v.get("box"),"unbound guide")
        m.update(near_points=len(hint["near"]),near_q6=float(np.median(np.asarray(hint["near"])[:,2])))
    if v.get("box") or v["reason"]=="occluded_carton":
        d=v["visibility"]
        require(visibility.valid(d) and visibility.blocked(d)==(not v.get("box")),"missing visibility")
        m.update(visibility=d)
    if v.get("box"):
        b=v["box"]
        require(not b["accuracy_verified"] and v["lid"]["rear_cells"]>=2 and v["depth_proof"]["cells"]>=4
            and (v["engine"]!="native_roof" or roof_contract.valid_record(v)),"unverified")
        if v.get("proposal")=="upright_votes":require(votes.valid(v["wall"]),"unverified votes")
        m.update(dims=b["dims"],volume=b["volume_cm3"],distance=b["rig_range_mm"],
                 points=v["face_support"],profile="edges" in v,integrated="crossing" in v)
    return m


def paired(count,returns):
    require(1<=count<=450 and old.attach() and votes.attach(),"setup")
    if returns:require(support_vote.attach(),"support module")
    cv2.setNumThreads(1)
    _,geom,_=current()
    client=HTTPConnection("127.0.0.1",18613,timeout=3.)
    rows=[]
    deadline=time.monotonic()+145.
    last=""
    try:
        while len(rows)<count and time.monotonic()<deadline:
            client.request("GET","/live?align=0&after="+quote(last,safe=""),headers={"X-OmniStereo":"osc9-v11"})
            r=client.getresponse()
            payload=r.read(3000000)
            if r.status==204 or (r.status==200 and r.getheader("Content-Type","").startswith("application/json")):
                time.sleep(.025)
                continue
            require(r.status==200,"endpoint unavailable")
            meta,_=check(payload,geom)
            require(meta["key"]!=last,"duplicate frame")
            last=meta["key"]
            raw=memoryview(payload)[4+int.from_bytes(payload[:4],"little"):]
            f=meta["frame"]
            row=dict(id=f["id"],generation=f["generation"],crc=f["crc"],tick=f["tick"])
            variants=[("old",old.solve),("vote",votes.camera),("route",return_gate.solve if returns else wall_route.solve)]
            i=len(rows)%3
            for key,query in variants[i:]+variants[:i]:
                t=time.perf_counter()
                res=query(meta,raw)
                row[key]=measure(res,1000*(time.perf_counter()-t))
                if returns and key=="route" and res.get("box"):
                    require(return_gate.return_record(res) or return_gate.direct_record(res),"no evidence")
            rows.append(row)
            del payload,raw
    finally:client.close()
    require(len(rows)==count and len({(r["generation"],r["id"],r["tick"]) for r in rows})==count,
          "insufficient fresh frames")
    common=[r for r in rows if all("dims" in r[k] for k,_ in variants)]
    out=dict(n=count,shared=len(common))
    for key,_ in variants:
        ok=[a[key] for a in rows if "dims" in a[key]]
        group=out[key]=dict(n=len(ok),reasons=dict(Counter(a[key]["reason"] for a in rows)),
             ms=np.percentile([a[key]["ms"] for a in rows],[50,95]).round(3).tolist())
        group["guided"]=sum("near_points" in a[key] for a in rows)
        for tag,samples in (("all",ok),("common",[r[key] for r in common])):
            if samples:
                z=[x["dims"]+[x["volume"],x["distance"]] for x in samples]
                group[tag]=np.percentile(z,[5,50,95],axis=0).round(3).tolist()
    root=RESULTS/("upright_paired_"+stamp())
    root.mkdir()
    proofs={p.name:sha(p) for p in (Path(__file__),Path(old.__file__),Path(visibility.__file__),
               Path(votes.__file__),Path(roof_contract.__file__),Path(wall_route.__file__),
               old.MODULE,votes.MODULE,*votes.SOURCES,*old.SOURCES)}
    if returns:
        for p in (Path(return_gate.__file__),Path(surface_hint.__file__),Path(support_vote.__file__),
                  support_vote.MODULE,*support_vote.SOURCES):proofs[p.name]=sha(p)
    digest=store(root/"numeric.json",dict(physical=True,accuracy_verified=False,returns=returns,
                 results=rows,summary=out,code=proofs),True)
    print(root.name,digest)
    print(out)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--count",type=int,default=120)
    p.add_argument("--returns",action="store_true",help="check both visible walls on this exposure")
    paired(**vars(p.parse_args()))
