"""Counterexamples for the numerical carton window. Pure metadata only."""
from test_field_window import row,Window,Obj,TemporaryDirectory,Path,WORK,json,evaluate
from geometry_v11.measure import identity
from geometry_v11.field_window import summarize
from dev_pixels import require


def run():
    with TemporaryDirectory(dir=WORK) as td:
        out=Path(td)
        (out/"start.json").write_bytes(b"{}")
        clock=[200.]
        win=Window(out,clock=lambda:clock[0])
        frames=[dict(row(i),raw=object()) for i in range(450)]
        ring=frames[:8]
        source=Obj(rx=Obj(closed=False,read=lambda t:(38,ring,30,{})),
                   geom=Obj(identity=lambda f:None),follow=Obj(active=lambda:False),
                   latest=lambda:(38,frames[0],30,{}))
        require(win.begin(source,"carton")["ok"],"admission")
        jobs=[]
        for f in ring:
            meta=dict(frame=identity(f),rx_generation=38)
            require(win.start_carton(source,dict(meta,rx_generation=39),f["raw"]) is None,"host gen")
            require(win.start_carton(source,meta,object()) is None,"other payload")
            slot=win.start_carton(source,meta,f["raw"])
            require(slot is not None and win.start_carton(source,meta,f["raw"]) is None,"duplicate")
            v=dict(frame=meta["frame"],method="carton",inherited_dimensions=False,
              shared=False,accuracy_verified=False,ms=10.,host_ms=23.,reason="verified_carton",
              surface=dict(found=True),plane=True,face_support=120,depth_proof=dict(cells=6),
              lid=dict(rear_cells=3),box=dict(dims=[150,100,80],volume_cm3=1200.,
                                      xyz=[15,0,940],rig_range_mm=940.,accuracy_verified=False))
            jobs.append((slot,v))
        jobs[1][1]["lid"]["rear_cells"]=1
        jobs[2][1]["shared"]=True
        jobs[3][1]["inherited_dimensions"]=True
        jobs[4][1]["box"]["accuracy_verified"]=True
        jobs[5][1]["frame"]=jobs[0][1]["frame"]
        jobs[6][1]["consensus"]=dict(n=8)
        for i,(slot,v) in reversed(list(enumerate(jobs))):
            win.solved("carton",i!=7,v,slot=slot)
        # An independent generic or eight-exposure fit cannot boost the count.
        win.started_solve("rigid",38,ring[3])
        win.solved("rigid",True,jobs[0][1])
        clock[0]=215.4
        win.collect(frames)
        state=win.read()
        record=json.loads((out/(state["name"]+".json")).read_bytes())
        report=state["summary"]
        q=report["solvers"]["carton"]
        require(q["attempts"]==450 and q["attempted"]==8 and q["not_attempted"]==442 and
                q["faults"]==6 and q["published"]==1 and report["full"]==1 and
                report["faults"]==["worker_error"],"unsupported model counted")
        require(evaluate(record,1000,[150,100,80,940])["object_and_center_rate"]==1./450.,"accuracy")
        rows=record["attempts"]
        require("missing_outcomes" in summarize(record["frames"],rows[:-1],"carton")["faults"],"missing")
        require("duplicate_solve" in summarize(record["frames"],rows+rows[:1],"carton")["faults"],"duplicate")
    print("PASS stale, duplicates, shared/static, inherited, unbound or unverified carton record")


if __name__=="__main__":run()
