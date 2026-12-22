"""Read the same live endpoint as the parcel tab. No saved image or calibration."""
from facet_survey import current,check,require,HTTPConnection,stamp,RESULTS,store,time,np,argparse,Counter
from urllib.parse import quote


def audit(meta):
    item=meta["shots"]["carton"]
    require(meta["frame"]==item["frame"] and item["key"]==meta["key"]
            and item["method"]=="carton" and item["inherited_dimensions"] is False
            and item["accuracy_verified"] is False,"misbound result")
    z=dict(id=meta["frame"]["id"],tick=meta["frame"]["tick"],generation=meta["frame"]["generation"],
           reason=item["reason"],ms=item["ms"],age_ms=item["age_ms"],engine=item.get("engine","python"))
    if "plane" in item:
        s=item["surface"]
        require(not meta["dim"] and not meta["loc_error"] and meta["loc_ok"] and
                s["found"] and item["face_support"]>=40,"invalid panel")
        z.update(face_points=item["face_support"],roi=s["roi"],uv=s["uv"],xyz=s["xyz"])
    if item.get("box"):
        require("roi" in z and item["reason"]=="verified_carton" and item["depth_proof"]["cells"]>=4
                and item["lid"]["rear_cells"]>=2,"insufficient proof")
        b=item["box"]
        z.update(dims=b["dims"],volume_cm3=b["volume_cm3"],rig_range_mm=b["rig_range_mm"],
                 proof=item["depth_proof"],lid=item["lid"])
    return z


def summarize(rows):
    out=dict(n=len(rows),faces=sum("roi" in r for r in rows),models=sum("dims" in r for r in rows),
             reasons=dict(Counter(r["reason"] for r in rows)),engines=dict(Counter(r["engine"] for r in rows)))
    for name in ("roi","uv","dims","volume_cm3","rig_range_mm","ms","age_ms"):
        values=[r[name] for r in rows if name in r]
        if values:out[name]=np.percentile(values,[5,50,95],axis=0).round(4).tolist()
    return out


def observe(seconds):
    require(3<=seconds<=240,"duration")
    _,geom,_=current()
    h=HTTPConnection("127.0.0.1",18613,timeout=2.)
    t0=time.monotonic();last=""
    rows=[];waiting=0
    try:
        while time.monotonic()-t0<seconds:
            h.request("GET","/live?carton=1&after="+quote(last,safe=""),headers={"X-OmniStereo":"osc9-v11"})
            r=h.getresponse();payload=r.read(3000000)
            if r.status==204 or (r.status==200 and r.getheader("Content-Type")=="application/json"):
                waiting+=1;time.sleep(.021);continue
            require(r.status==200,"service unavailable")
            m,planes=check(payload,geom)
            require(m["key"]!=last,"duplicate result")
            last=m["key"]
            rows.append(audit(m))
            del planes,payload
    finally:h.close()
    stats=dict(summarize(rows),seconds=time.monotonic()-t0,empty_polls=waiting)
    require(rows,"no measurements")
    dest=RESULTS/("parcels_"+stamp());dest.mkdir()
    store(dest/"numeric.json",dict(physical=True,continuous=False,accuracy_verified=False,
          rows=rows,stats=stats),True)
    print(dest.name,stats,flush=True)


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("--seconds",type=int,default=10)
    observe(**vars(parser.parse_args()))
