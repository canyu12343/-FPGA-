"""Explicit on-demand static diagnostic. Keep only numbers. Never write camera payloads."""
import argparse,time,json,zlib
from http.client import HTTPConnection
from collections import Counter
from facet_survey import current,require,np,m,RESULTS,store,stamp
from geometry_v11 import precision_shot as ps


def request(geom):
    c=HTTPConnection("127.0.0.1",18613,timeout=6.)
    try:
        headers={"X-OmniStereo":"osc9-v11","Origin":"http://127.0.0.1:18613","X-Observation":"lines"}
        c.request("POST","/static8",headers=headers)
        r=c.getresponse()
        v=r.read(3000000)
        require(r.status==200,"carton snapshot endpoint unavailable")
        if r.getheader("Content-Type","").startswith("application/json"):
            u=json.loads(v)
            require(u["ok"] is False and u["why"] not in
                    ("busy","field_trial","desk_active","following","carton_unavailable","precise_unavailable"),"another operation active")
            return dict(reason=u["why"])
        n=int.from_bytes(v[:4],"little")
        s=json.loads(v[4:4+n])
        buf=memoryview(v)[4+n:]
        item=s["shots"]["rigid"]
        f=s["frame"]
        require(s["ok"] and s["live"] and s["source"]=="rigid" and
                f["epoch"]==geom.wire.epoch and f["cal"]==geom.wire.calib_id and
                s["cam"]==m.camera(geom) and len(buf)==640*480*7 and zlib.crc32(buf)==f["crc"],"binding")
        obs=item["consensus"]
        samples=obs["samples"]
        require(ps.valid(item) and item["frame"]==f and item["key"]==s["key"] and
                s["loc_ok"] and not s["loc_error"] and not s["dim"],"missing support")
        model=item["box"]
        b=m.geometry(model["dims"],model["corners"],s["cam"],model["xyz"])
        require(b==model,"bad geometry")
        return dict(reason="ok",start=samples[0]["id"],end=f["id"],dims=b["dims"],
                    volume_cm3=b["volume_cm3"],rig_range_mm=b["rig_range_mm"],single=obs["last_dims"],
                    proof=[p["depth_proof"]["basis"] for p in obs["checks"]],vertex_px=obs["vertex_px"],
                    delta_mm=obs["delta_mm"],ms=item["ms"],capture_ms=obs["capture_ms"],age_ms=item["age_ms"])
    finally:c.close()


def run(count):
    require(1<=count<=96,"short check")
    _,geom,_=current()
    out=[]
    previous=None
    for j in range(count):
        if j:time.sleep(.31)
        item=request(geom)
        if "end" in item:
            if previous is not None:require(0<((item["start"]-previous)&0xffffffff)<0x80000000,"overlapping records")
            previous=item["end"]
        out.append(item)
    cases=Counter(v["reason"] for v in out)
    print(dict(cases))
    summary={}
    for k in ("single","dims","volume_cm3","rig_range_mm","vertex_px","delta_mm","ms","capture_ms","age_ms"):
        a=[r[k] for r in out if k in r]
        if a:
            summary[k]=np.percentile(a,[5,50,95],axis=0).round(4).tolist()
            print(k,summary[k])
    p=RESULTS/("precise_static_"+stamp())
    p.mkdir()
    print(p.name,store(p/"numeric.json",dict(physical=True,accuracy_verified=False,rows=out,
               reasons=dict(cases),summary=summary),True))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--count",type=int,default=20)
    run(**vars(p.parse_args()))
