"""Temporary simulated trial only. No photos or synthetic receipts in field results."""
from test_field_window import row,Window,Obj,TemporaryDirectory,Path,WORK,json,digest
from geometry_v11.measure import identity
from test_island import metadata,bridge,im,poses,require,scene
import score_window as judge


def check(folder):
    judge.RESULTS=folder
    out=folder/"station_20000101_000000_000000"
    out.mkdir()
    manifest=dict(binding=dict(epoch=95,wire_id=8645,accuracy_verified=False),
                  carton_model="native_roof",kernels=dict(island="synthetic",crease="synthetic"))
    start=out/"start.json"
    start.write_text(json.dumps(manifest),encoding="ascii")
    mu=[200.]
    win=Window(out,clock=lambda:mu[0])
    frames=[dict(row(i),raw=object()) for i in range(450)]
    src=Obj(rx=Obj(closed=False,read=lambda t:(38,frames[:8],30,{})),
            geom=Obj(identity=lambda f:None),follow=Obj(active=lambda:False),
            latest=lambda:(38,frames[0],30,{}))
    require(win.begin(src,"carton")["ok"],"admission")
    m=metadata()
    optical=im.camera(m,scene(m["cam"]).tobytes())
    proposal=im.camera(m,bridge(m["cam"],next(poses()),"bar").tobytes())
    require(optical.get("box") and im.valid_record(proposal),"fixtures")
    masked=dict(method="carton",engine="native_roof",reason="occluded_carton",
                visibility=dict(proposal["visibility"],outside_l=proposal["visibility"]["rows"]))
    for i,item in enumerate((optical,proposal,proposal,proposal,proposal,masked,proposal)):
        f=frames[i]
        certificate=identity(f)
        slot=win.start_carton(src,dict(frame=certificate,rx_generation=38),f["raw"])
        require(slot is not None,"invalid slot")
        result=dict(item,frame=certificate,inherited_dimensions=False,shared=False,
                    accuracy_verified=False,ms=8.,host_ms=9.)
        if i==3:result.pop("island")
        if i==4:result["island"]=dict(item["island"],rear=0)
        if i==6:result["visibility"]=masked["visibility"]
        win.solved("carton",i!=2,result,slot=slot)
    mu[0]=215.4
    win.collect(frames)
    path=out/(win.read()["name"]+".json")
    valid=judge.checked(path)
    require(valid["report"]["full"]==2 and valid["report"]["solvers"]["carton"]["faults"]==3,
            "missing support or stale result accepted")
    row2=next(a for a in valid["attempts"] if "island" in a)
    require(row2["island"]==proposal["island"],"lost Q6 evidence")
    def reject():
        payload=json.dumps(valid).encode("ascii")
        path.write_bytes(payload)
        path.with_suffix(".sha256").write_text(digest(payload),encoding="ascii")
        try:judge.checked(path)
        except (AssertionError,RuntimeError,ValueError):return
        raise AssertionError("accepted malformed proposal")
    require(any(a["reason"]=="occluded_carton" for a in valid["attempts"] if "reason" in a),"lost veto")
    record=row2["visibility"]
    row2["visibility"]=masked["visibility"]
    reject()
    row2.pop("visibility")
    reject()
    row2["visibility"]=record
    row2["island"]["rear"]=0
    reject()
    row2.pop("island")
    reject()
    row2.pop("proposal")
    reject()
    print("PASS same-exposure proposal evidence, stale measurement, missing and altered receipts")


if __name__=="__main__":
    require(im.attach(),"build Q6 kernel")
    with TemporaryDirectory(dir=WORK) as td:check(Path(td).resolve())
