"""Adversarial activation checks and actual controller traversal, without sockets."""
from test_follow import (inputs,Manual,fresh,reject,SimpleNamespace,ui,follow,threading,time,
        m,get,require,np,argparse,folder,sha)
from profile_predict import signature,reference_pass
from geometry_v11 import table_native,fixed_session as fs,coupled


def arrange(geom,frames):
    blank=tuple(x.astype("f") for x in m.planes(frames[0])[:2])
    data=m.planes(frames[1])
    cam=m.camera(geom)
    value,pack=reference_pass(data,cam,blank)
    fs.verify_box(value,data,cam)
    src=m.identity(frames[1])
    base=m.identity(frames[0])
    mod=dict(coupled.prepare(value,data,cam),frame=src,key=ui.tag(frames[1]),views=[src],empty=base)
    bench=SimpleNamespace(lock=threading.Lock(),initial=(mod,pack),expires=time.perf_counter()+90.,
                           empty_id=base,pose_id=src)
    rx=Manual()
    ctrl=follow.Follow(SimpleNamespace(rx=rx,geom=geom,bench=bench))
    meta=ui.info(geom,fresh(frames[1]),30.,30.,{},time.perf_counter())
    meta.update(source="rigid",shots=dict(rigid=mod))
    ctrl.offer(meta,frames[1]["raw"])
    require(meta.get("can_remeasure") is True,"valid bench")
    return ctrl,meta["track_offer"],bench,rx


def negatives(geom,frames):
    ctrl,token,desk,rx=arrange(geom,frames)
    ask=lambda:ctrl.command("remeasure",token)
    require(not ctrl.command("remeasure","invalid")["ok"],"invalid token")
    desk.lock.acquire()
    try:require(not ask()["ok"],"concurrent acquisition")
    finally:desk.lock.release()
    for name,val in (("pose_id",m.identity(frames[2])),("initial",None),("empty_id",m.identity(frames[1])),
                     ("expires",time.perf_counter()-1)):
        old=getattr(desk,name)
        setattr(desk,name,val)
        require(not ask()["ok"] and not ctrl.active(),"unbound "+name)
        setattr(desk,name,old)
    require(ask()["ok"] and not ask()["ok"] and not ctrl.command("follow",token)["ok"],"capability reuse")
    job=ctrl.job
    rx.frames=[fresh(frames[1])]
    job["valid_until"]=time.perf_counter()-1
    reject(lambda:ctrl.tick(job))
    ctrl.command("unfollow","")
    require(not ctrl.job and not ctrl.history and not ctrl.offered,"retained job")
    print("PASS missing, concurrent, mismatched, replayed, expired and cleared workbench")


def run(series,label):
    require(table_native.attach(),"native kernel unavailable")
    checked=accepted=lost=expected=0
    stamp=signature()
    for n,(geom,frames,_) in enumerate(inputs(series,label)):
        profile=folder(series)/("group_%02d"%n)/("profile_"+label+".json")
        data=get(profile)
        require(data["source"]==sha(profile.parent/"summary.json") and stamp==data["signature"],"reference")
        if n==0:negatives(geom,frames)
        ctrl,token,desk,rx=arrange(geom,frames)
        require(ctrl.command("remeasure",token)["mode"]=="measure","operation")
        stop=False
        for i,(f,known) in enumerate(zip(frames[1:],data["records"],strict=True),1):
            target=known["methods"]["edges"].get("box")
            if i>1:expected+=int(bool(target))
            if stop:continue
            rx.frames=[fresh(f)]
            try:require(ctrl.tick(ctrl.job),"tick")
            except m.NUMERIC as ex:
                print(n,i,"stopped",str(ex))
                require(i<8 or not target,"substitution reference")
                lost+=1
                stop=True
                continue
            state,result=ctrl.snapshot(f)
            require(state["mode"]=="measure" and result["label"]=="remeasured" and
                    not result["inherited_dimensions"] and result["frame"]==m.identity(f) and
                    result["depth_proof"]["cells"]>=4 and i<8,"wrong output")
            if i==1:checked+=1
            else:
                require(target and np.max(abs(np.array(target["dims"])-result["box"]["dims"]))<.001,
                        "stale or inherited dimensions")
                accepted+=1
        ctrl.command("unfollow","")
    require(checked>0 and lost==8 and accepted<=expected,"controller trajectory")
    print("PASS",checked,"starts",accepted,"motion observations vs",expected,"individual pose refinements")


if __name__=="__main__":
    ap=argparse.ArgumentParser()
    ap.add_argument("series")
    ap.add_argument("label")
    args=ap.parse_args()
    run(args.series,args.label)
