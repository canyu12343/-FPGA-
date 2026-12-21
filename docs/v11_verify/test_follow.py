"""Controller replay with CRC-checked synthetic frames; never open a camera."""
from motion_predict import (folder,context,restore,stamp,require,m,sha,np,get,Path,time,argparse)
from geometry_v11 import dashboard as ui,follow
from types import SimpleNamespace
from copy import deepcopy
import threading,subprocess


def inputs(series,label):
    require(series.startswith("Move") and label.isalnum(),"series")
    root=folder(series)
    code=stamp()
    _,_,geom,_,_,proof=context(get(root/"group_00/summary.json")["inputs"]["key"])
    require(proof["generated_in_memory"] and not proof["physically_captured"],"test origin")
    for j in range(8):
        g=root/("group_%02d"%j)
        q=g/"summary.json"
        grp=get(q)
        track=get(g/("track_"+label+".json"))
        require(track["versions"]==code and track["source"]==sha(q) and
                track["synthetic"] and grp["inputs"]==proof,"changed trial")
        frames=[restore(g,r,geom) for r in grp["frames"]]
        yield geom,frames,track["records"]


def locked(f,geom,obs):
    now=time.perf_counter()
    f=dict(f,seconds=now)
    meta=ui.info(geom,f,30.,30.,dict(complete=1),now)
    src=obs["estimates"]["fixed"]
    seed=m.identity(f)
    require(seed==obs["identity"] and "box" in src,"a previously solved acquisition is required")
    shot=dict(src,key=ui.tag(f),frame=seed,views=[seed])
    return dict(meta,source="rigid",shots=dict(rigid=shot))


def fresh(f,dt=0.):
    return dict(f,seconds=time.perf_counter()-dt)


def reject(fn):
    try:fn()
    except m.NUMERIC:return
    raise AssertionError("accepted invalid observation")


def negatives(geom,frames,ref):
    f=frames[1]
    meta=locked(f,geom,ref[0])
    raw=f["raw"]
    seed=follow.prepare(meta,raw,geom)
    reject(lambda:follow.prepare(meta,raw[:-1],geom))
    reject(lambda:follow.prepare(meta,frames[2]["raw"],geom))
    reject(lambda:follow.prepare(dict(meta,key="x"),raw,geom))
    reject(lambda:follow.prepare(dict(meta,source="live"),raw,geom))
    no=deepcopy(meta)
    no["shots"]["rigid"]["inherited_dimensions"]=True
    reject(lambda:follow.prepare(no,raw,geom))
    old=deepcopy(meta)
    old["shots"]["rigid"]["box"]["corners"][3][2]+=10.
    reject(lambda:follow.prepare(old,raw,geom))
    for bad in ("generation","calib_id","cfg_epoch"):
        reject(lambda:follow.step(geom,seed,fresh(dict(f,**{bad:f[bad]+1}))))
    ident=m.identity(f)
    reject(lambda:follow.link(ident,ident))
    reject(lambda:follow.link(ident,m.identity(frames[3])))
    reject(lambda:follow.link(ident,dict(m.identity(frames[2]),tick=ident["tick"])))
    for k in ("left","right","conf","disp_q"):
        b=dict(frames[2],**{k:np.zeros_like(frames[2][k])})
        reject(lambda:follow.step(geom,seed,fresh(b),ident))
    rx=Manual()
    r=follow.Follow(SimpleNamespace(rx=rx,geom=geom))
    r.offer(meta,raw)
    r.offered["at"]-=31.
    require(not r.command("follow",meta["track_offer"])["ok"],"expiry")
    r.offer(meta,raw)
    require(r.command("follow",meta["track_offer"])["ok"],"arm")
    rx.frames=[fresh(f,.5)]
    reject(lambda:r.tick(r.job))
    rx.frames=[fresh(f)]
    require(r.tick(r.job),"fresh")
    require(r.snapshot(frames[2])[1] is None,"wrong frame drew geometry")
    rx.frames=[fresh(frames[3])]
    reject(lambda:r.tick(r.job))
    state,shot=r.snapshot(dict(f,generation=2))
    require(state["phase"]=="lost" and not shot and not r.history and not r.job,"bad reset")
    print("PASS wrong age, frame, CRC, non-rigid, shape, epoch, generation, timer, gaps and missing eyes or Q6")


class Manual:
    closed=False
    failure=""
    def read(self,now):return 1,self.frames,30.,dict(complete=len(self.frames))


def exact(series,label):
    total=0
    accepted=0
    for k,(geom,frames,history) in enumerate(inputs(series,label)):
        if k==0:negatives(geom,frames,history)
        rx=Manual()
        controller=follow.Follow(SimpleNamespace(geom=geom,rx=rx))
        first=frames[1]
        meta=locked(first,geom,history[0])
        controller.offer(meta,first["raw"])
        ok=[bool(r["estimates"]["fixed_pose"].get("box")) for r in history]
        require(("track_offer" in meta)==ok[0],"wrong seed gate")
        if not ok[0]:continue
        require(not controller.command("follow","wrong")["ok"],"unbound approval")
        token=meta["track_offer"]
        require(controller.command("follow",token)["ok"] and not controller.command("follow",token)["ok"],
                "one-time start")
        accepted+=1
        for i,(f,r) in enumerate(zip(frames[1:],history,strict=True)):
            rx.frames=[fresh(f)]
            ok_i=ok[i]
            try:
                update=controller.tick(controller.job)
            except m.NUMERIC:
                require(not ok_i,"unexpected loss")
                break
            require(update and ok_i,"unexpected pose after visibility loss")
            state,value=controller.snapshot(f)
            actual=value["box"]
            prior=r["estimates"]["fixed_pose"]["box"]
            require(state["phase"]=="live" and value["inherited_dimensions"] and
                    np.allclose(actual["xyz"],prior["xyz"],atol=1.e-5) and
                    np.allclose(actual["dims"],history[0]["estimates"]["fixed"]["box"]["dims"],atol=1.e-5)
                    and value["frame"]==m.identity(f) and value["source_frame"]==m.identity(first),"state mismatch")
            if i>0:total+=1
        require(controller.command("unfollow","")["ok"] and not controller.history,"clear")
    print("PASS same controller for",accepted,"starts",total,"subsequent checked poses")


class Monitor:
    """Stationary bench, then six real RTL stimuli and a different item."""
    closed=False
    failure=""
    def __init__(self,frames):
        self.frames=frames
        self.begin=time.perf_counter()
        self.followed=None
    def read(self,now):
        end=int((now-self.begin)*30.)+108
        if self.pipe.follow.active() and self.followed is None:self.followed=end
        def sample(i):
            n=0 if self.pipe.bench.back is None else 1
            if self.followed is not None:
                step=i-self.followed
                n=min(7,max(1,2+step-50)) if step<105 else 8 if step<125 else 9
            f=self.frames[n]
            return dict(f,seconds=now-(end-i)/30.,frame_id=i,certificate=dict(f["certificate"],tick=899517*i))
        return 1,[sample(i) for i in range(end-7,end+1)],30.,dict(complete=end)


def browser(series,label,remeasure=False):
    if remeasure:
        from geometry_v11 import table_native
        require(table_native.attach(),"build current shape kernel")
    geom,frames,_=next(inputs(series,label))
    rx=Monitor(frames)
    pipe=rx.pipe=ui.Pipeline(rx,geom,methods=())
    with ui.Server(pipe,0) as srv:
        h,mime=srv.assets["/"]
        h=h.replace(b"<body>",b'<body data-test="tracker">')
        h=h.replace("实测标定 · 尺寸精度待实物核验".encode(),"合成测试".encode())
        srv.assets["/"]=(h,mime)
        t=threading.Thread(target=srv.serve_forever,daemon=True)
        t.start()
        worker=threading.Thread(target=pipe.follow.run,daemon=True)
        worker.start()
        try:
            subprocess.run(["node",str(Path(__file__).with_name("check_remeasure.cjs" if remeasure else "check_follow.cjs")),srv.origin],timeout=80,check=True)
        finally:
            pipe.stop.set();worker.join(1);srv.shutdown()
            print("frames",pipe.follow.counts)
        require(not worker.is_alive() and not pipe.follow.job and not pipe.follow.history,"uncleared job")

if __name__=="__main__":
    cli=argparse.ArgumentParser()
    cli.add_argument("series")
    cli.add_argument("label")
    cli.add_argument("--browser",action="store_true")
    cli.add_argument("--remeasure",action="store_true")
    a=cli.parse_args()
    if a.browser or a.remeasure:browser(a.series,a.label,a.remeasure)
    else:exact(a.series,a.label)
