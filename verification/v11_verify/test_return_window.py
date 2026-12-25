"""Temporary simulated trial only. No photos or synthetic receipts in field results."""
from test_field_window import row,Window,Obj,TemporaryDirectory,Path,WORK,json,digest
from geometry_v11.measure import identity
from test_return import metadata,solve,rg,alternate,require,scene
from test_visibility import screen
from geometry_v11 import surface_hint
import score_window as judge


def check(folder):
    judge.RESULTS=folder
    out=folder/"station_20000101_000000_000000"
    out.mkdir()
    manifest=dict(binding=dict(epoch=95,wire_id=8645,accuracy_verified=False),
                  carton_model="native_roof",kernels=dict(support_vote='synthetic',wall='synthetic',crease='synthetic'))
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
    raw=scene(m["cam"])
    v=solve(m,raw.tobytes())
    t=alternate()
    covered=screen(m,raw,v,.2,.48)
    cue=surface_hint.guide(v["plane"]["corners"],m["cam"],rg.carton_now.decoded(covered.tobytes()))
    mask=dict(method="carton",engine="native_roof",reason="near_surface",guide=cue)
    for i,item in enumerate((v,t,mask,t,t,t,t,mask)):
        f=frames[i]
        key=identity(f)
        slot=win.start_carton(src,dict(frame=key,rx_generation=38),f["raw"])
        require(slot is not None,"admission")
        result=dict(item,frame=key,inherited_dimensions=False,shared=False,
                 accuracy_verified=False,ms=8.,host_ms=9.)
        if i==3:result.pop("rim_votes")
        if i==4:result["return_face"]=dict(t["return_face"],winning=0)
        if i==5:result["support_fit"]=dict(t["support_fit"],scale=5.)
        if i==7:result["surface"]=v["surface"]
        win.solved("carton",i!=6,result,slot=slot)
    mu[0]=215.4
    win.collect(frames)
    path=out/(win.read()["name"]+".json")
    valid=judge.checked(path)
    require(valid["report"]["full"]==2 and valid["report"]["solvers"]["carton"]["faults"]==4,
          "ineligible box or bad wall witness")
    require(any("near_samples" in a for a in valid["attempts"]),"lost diagnostic")
    choice=next(a for a in valid["attempts"] if "return_face" in a)
    require(choice["rim_votes"]==t["rim_votes"],"missing rim support")
    def reject():
        payload=json.dumps(valid).encode("ascii")
        path.write_bytes(payload)
        path.with_suffix(".sha256").write_text(digest(payload),encoding="ascii")
        try:judge.checked(path)
        except (AssertionError,RuntimeError,ValueError):return
        raise AssertionError("accepted swapped witness")
    for k in ("rim_votes","return_face","top_check","wall","visibility","support_fit","proposal"):
        v=choice.pop(k)
        reject()
        choice[k]=v
    choice["proposal"]="upright_front"
    reject()
    print("PASS direct and alternate evidence, stale, foreground and tamper controls")


if __name__=="__main__":
    require(rg.votes.attach() and rg.direct.attach(),"build both")
    with TemporaryDirectory(dir=WORK) as td:check(Path(td).resolve())
