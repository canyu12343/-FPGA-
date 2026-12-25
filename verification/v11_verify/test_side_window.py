"""Reproduce the field record contract on synthetic views, including an occluder."""
from test_field_window import row,Window,Obj,TemporaryDirectory,Path,WORK,json,digest
from geometry_v11.measure import identity
from test_side_measure import metadata,scene,sm,angled,build,screen,require
import score_window as judge


def check(folder):
    judge.RESULTS=folder
    out=folder/"station_20000101_000000_000000"
    out.mkdir()
    manifest=dict(binding=dict(epoch=95,wire_id=8645,accuracy_verified=False),
                  carton_model="native_roof",kernels=dict(corner='synthetic',support_vote='synthetic',wall='synthetic',crease='synthetic'))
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
    im=scene(m["cam"],**list(angled())[48])
    raw=im.tobytes()
    t=sm.camera(m,raw)
    direct=sm.solve(m,raw)
    folded=screen(m,im,t,.79,1.3,near=.93,shade=29)
    partial=sm.solve(m,folded.tobytes())
    require(sm.complete_record(t) and direct.get("exterior") and partial.get("side_witness"),"controls")
    for i,item in enumerate((t,partial,direct,t,partial,t,partial,t,direct,partial)):
        f=frames[i]
        src.rx.read=lambda now:(38,frames[max(0,i-7):i+1],30,{})
        key=identity(f)
        slot=win.start_carton(src,dict(frame=key,rx_generation=38),f["raw"])
        require(slot is not None,"admission")
        result=dict(item,frame=key,inherited_dimensions=False,shared=False,accuracy_verified=False,ms=8.,host_ms=9.)
        if i==3:result.pop("closure")
        if i==4:result["side_witness"]=dict(partial["side_witness"],height=0)
        if i==5:result["return_face"]=dict(t["return_face"],confirmed=0)
        if i==8:result["exterior"]=[dict(x,near=15) for x in direct["exterior"]]
        if i==9:result["box"]=t["box"]
        win.solved("carton",i not in (6,7),result,slot=slot)
    mu[0]=215.4
    win.collect(frames)
    path=out/(win.read()["name"]+".json")
    valid=judge.checked(path)
    require(valid["report"]["full"]==2 and valid["report"]["solvers"]["carton"]["faults"]==5,
            "bad attempts not excluded")
    require(sum("side_witness" in a for a in valid["attempts"])==1,"stale observation")
    def reject():
        payload=json.dumps(valid).encode("ascii")
        path.write_bytes(payload)
        path.with_suffix(".sha256").write_text(digest(payload),encoding="ascii")
        try:judge.checked(path)
        except (AssertionError,RuntimeError,ValueError):return
        raise AssertionError("accepted swapped witness")
    for field in ("side_witness","closure","exterior"):
        choice=next(a for a in valid["attempts"] if field in a)
        for k in ("proposal",field):
            v=choice.pop(k)
            reject()
            choice[k]=v
    choice=next(a for a in valid["attempts"] if "closure" in a)
    for k in ("ends","wall","return_face","visibility","top_check"):
        v=choice.pop(k)
        reject()
        choice[k]=v
    choice["closure"]["width"]+=1.
    reject()
    print("PASS independent side, partial side, standard outline, stale and mixed evidence")


if __name__=="__main__":
    build()
    with TemporaryDirectory(dir=WORK) as td:check(Path(td).resolve())
