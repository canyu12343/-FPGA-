"""Independent single-exposure comparisons via the active workstation.

No network configuration or UDP binding. This process never saves images,
disparity, point arrays, frame packets, or a replayable model. Its receipt
contains numerical estimates and rejection reasons only. No truth inputs.
"""
import argparse,time,zlib,json
from http.client import HTTPConnection
from urllib.parse import quote
from collections import Counter
from dev_pixels import Path,RESULTS,require,store,stamp,sha,np,cv2
from geometry_v11 import facet_edges as edge,measure as m,relief
from udp_contest_v9 import DTYPE
from live_binding import current


def sources():
    files=[Path(__file__),Path(edge.__file__),Path(relief.__file__),Path(m.__file__),
           Path(edge.geom.__file__),Path(edge.fixed_session.__file__)]
    return {p.name:sha(p) for p in files}


def check(v,geom):
    n=int.from_bytes(v[:4],"little")
    require(0<n<262144 and len(v)==n+4+640*480*7,"invalid response")
    r=json.loads(v[4:4+n]);raw=v[4+n:]
    f=r["frame"]
    require(r["source"]=="live" and r["available"] and r["live"] and
        f["cal"]==geom.wire.calib_id and f["epoch"]==geom.wire.epoch and r["cam"]==m.camera(geom)
        and zlib.crc32(raw)==f["crc"] and
        r["key"]=="%08x-%016x-%08x"%(f["id"],int(f["tick"]),f["crc"]),"source mismatch")
    return r,m.planes(np.frombuffer(raw,DTYPE).reshape(480,640))


def snap(c,geom,prev):
    stop=time.monotonic()+3
    while time.monotonic()<stop:
        try:
            c.request("GET","/live?align=0&after="+quote(prev,safe=""),
                      headers={"X-OmniStereo":"osc9-v11"})
            r=c.getresponse()
            v=r.read(3000000)
            if r.status==200 and r.getheader("Content-Type","").startswith("application/octet-stream"):
                meta,data=check(v,geom)
                if meta["key"]!=prev:return meta,data
        except (ConnectionError,TimeoutError):
            c.close()
        time.sleep(.03)
    raise TimeoutError("no fresh frame")


def numeric(value):
    box=value.get("box")
    out={k:value[k] for k in ("ms","checks","reason","depth_proof","relief","lid") if k in value}
    if box:
        require(not box["accuracy_verified"],"not a ground truth measurement")
        out.update({k:box[k] for k in ("dims","volume_cm3","xyz","rig_range_mm")})
    if "dims" in value:out.update(dims=value["dims"])
    return out


def methods(data,cam,legacy):
    result={}
    started=time.perf_counter()
    try:
        job=edge.prepare(data,cam)
    except m.NUMERIC as exc:
        job=None
        issue=str(exc)
    common=time.perf_counter()-started
    for name in [*edge.MODES]+(["joint_H","v7","rigid"] if legacy else []):
        start=time.perf_counter()
        try:
            if name in edge.MODES:
                if job is None:raise ValueError(issue)
                v=edge.solve(data,cam,name,job=job)
            elif name=="rigid":v=m.rigid(data,cam)
            else:v=m.legacy(data,cam,name)
        except m.NUMERIC as exc:v=dict(reason=str(exc)[:84])
        v["ms"]=1.e3*(time.perf_counter()-start+(common if name in edge.MODES else 0))
        result[name]=numeric(v)
    return result


def run(count,legacy):
    require(0<count<=240,"bounded field survey")
    cv2.setNumThreads(1)
    binding,geom,_=current()
    cam=m.camera(geom)
    versions=sources()
    c=HTTPConnection("127.0.0.1",18613,timeout=2)
    rows=[]
    key=""
    path=RESULTS/("facets_"+stamp())
    path.mkdir()
    print(path.name,flush=True)
    try:
        for k in range(count):
            try:r,d=snap(c,geom,key)
            except TimeoutError:
                rows.append(dict(reason="no_live_frame"))
                continue
            key=r["key"]
            row={n:r[n] for n in ("frame","trusted","invalid","dt","dim","luma","hw","loc_ok","loc_error")}
            if not r["loc_ok"] or r["loc_error"] or r["dim"]:
                row.update(reason="dim" if r["dim"] else "locator_fault")
            else:row.update(values=methods(d,cam,legacy))
            rows.append(row)
            print(k,r["frame"]["id"],{n:np.round(v["dims"],2).tolist() if "dims" in v else
                v.get("reason") for n,v in row.get("values",{}).items()} or row.get("reason"),flush=True)
            del r,d
    finally:c.close()
    require(versions==sources(),"changed code")
    labels=list(edge.MODES)+(["joint_H","v7","rigid"] if legacy else [])
    summary={}
    for name in labels:
        values=[r.get("values",{}).get(name,r) for r in rows]
        ok=[v for v in values if "dims" in v]
        failed=Counter(v.get("reason") or "no_box" for v in values if "dims" not in v)
        info=dict(outputs=len(ok),failures=dict(failed))
        if ok:
            for k in ("dims","volume_cm3","xyz","rig_range_mm","ms"):
                if all(k in r for r in ok):
                    info[k]=np.percentile([r[k] for r in ok],[5,50,95],axis=0).round(5).tolist()
        print(name,info,flush=True)
        summary[name]=info
    print("SEALED",store(path/"summary.json",dict(sources=versions,epoch=geom.wire.epoch,
        physical=True,accuracy_verified=False,continuous=False,requested=count,summary=summary,rows=rows),True))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--count",type=int,default=32)
    p.add_argument("--legacy",action="store_true")
    run(**vars(p.parse_args()))
