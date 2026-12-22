"""Paired, on-demand technical comparison. No reference sizes or image output."""
import argparse
from carton_stats import current,check,require,HTTPConnection,stamp,RESULTS,store,time,np,quote,Counter
from facet_survey import cv2,Path,sha
from geometry_v11 import crease_native as optics,roof_contract,island_native as relief,visibility


def paired(count):
    require(1<=count<=450 and optics.attach() and relief.attach(),"setup")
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
            original={}
            for k in (0,1) if len(rows)%2==0 else (1,0):
                t=time.perf_counter()
                res=relief.solve(meta,raw) if k else optics.solve(meta,raw,roof=True)
                dt=1000.*(time.perf_counter()-t)
                original[k]=res
                summary=dict(reason=res["reason"],ms=dt,source=res.get("engine"),proposal=res.get("proposal"))
                if k and (res.get("box") or res["reason"]=="occluded_carton"):
                    check_v=res["visibility"]
                    require(visibility.valid(check_v) and visibility.blocked(check_v)==(not res.get("box")),
                            "invalid visibility witness")
                    summary.update(visibility=check_v)
                if res.get("box"):
                    require(res["depth_proof"]["cells"]>=4 and res["lid"]["rear_cells"]>=2 and
                      res["box"]["accuracy_verified"] is False and (res.get("engine")!="native_roof" or roof_contract.valid_record(res)),
                      "incomplete evidence")
                    b=res["box"]
                    summary.update(dims=b["dims"],volume=b["volume_cm3"],distance=b["rig_range_mm"],
                       corrected="edges" in res,crossing="crossing" in res,print_check="stripe" in res,
                       recovered=res.get("roof_mode")=="recovered")
                    if "island" in res:
                        require(k==1 and relief.valid_proposal(res["island"]),"invalid proposal")
                        summary.update(proof=res["island"])
                row[("before","after")[k]]=summary
            a,b=original[0],original[1]
            if b["reason"]!="occluded_carton":
                same=a=={k:v for k,v in b.items() if k!="visibility"}
                if "island" not in b:require(same,"changed original result")
                if a.get("box") and a.get("engine")=="native_roof":
                    require(same,"verified optical solution replaced")
            rows.append(row)
            del raw,payload
    finally:client.close()
    require(len(rows)==count and len({(r["generation"],r["id"],r["tick"]) for r in rows})==count,
          "insufficient fresh frames")
    def valid(v):return "dims" in v
    shared=[x for x in rows if valid(x["before"]) and valid(x["after"])]
    out=dict(n=count,common=len(shared),changed=dict(Counter(
        str((a["before"]["reason"],a["after"]["reason"])) for a in rows)))
    for key in ("before","after"):
        ok=[a[key] for a in rows if valid(a[key])]
        out[key]=dict(n=len(ok),recovered=sum(x["recovered"] for x in ok),
           integrated=sum(x["crossing"] for x in ok),stripes=sum(x["print_check"] for x in ok),
           ms=np.percentile([a[key]["ms"] for a in rows],[50,95]).round(3).tolist())
        for which,samples in (("all",ok),("paired",[a[key] for a in shared])):
            if samples:
                v=[x["dims"]+[x["volume"],x["distance"]] for x in samples]
                out[key][which]=np.percentile(v,[5,50,95],axis=0).round(3).tolist()
    out["alternatives"]=sum("proof" in a["after"] for a in rows)
    out["gains"]=sum(valid(a["after"]) and not valid(a["before"]) for a in rows)
    out["lost"]=sum(valid(a["before"]) and not valid(a["after"]) for a in rows)
    out["conflict"]=sum("proof" in a["after"] and valid(a["before"]) for a in rows)
    root=RESULTS/("q6_islands_"+stamp())
    root.mkdir()
    proofs={p.name:sha(p) for p in (Path(__file__),Path(optics.__file__),
                       Path(roof_contract.__file__),optics.MODULE,Path(relief.__file__),Path(visibility.__file__),relief.MODULE,*relief.SOURCES)}
    digest=store(root/"numeric.json",dict(physical=True,accuracy_verified=False,
                 results=rows,summary=out,code=proofs),True)
    print(root.name,digest)
    print(out)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--count",type=int,default=120)
    paired(p.parse_args().count)
