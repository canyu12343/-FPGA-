"""Only synthetic RTL exposures. Observer and timing checks run off the user port."""
from test_parcel_shot import Receiver,require,time,dash,m,threading,subprocess,Path,argparse,np,cv2
from entry_predict import acquire,restore,get
from geometry_v11 import precision_shot as shot
from copy import deepcopy


def station():
    cv2.setNumThreads(1)
    require(shot.pv.attach(),"build first")
    root,geom,_=acquire("Burst1")
    group=root/"group_01"
    refs=get(group/"summary.json")["frames"]
    frames=[restore(group,r,geom) for r in refs[1:9]]
    for i,f in enumerate(frames):
        f.update(frame_id=(i-3)&0xffffffff)
        f["certificate"].update(tick=(i*900000-2000000)&0xffffffffffffffff)
    pipe=dash.Pipeline(Receiver(frames),geom,methods=())
    pipe.hz=30.
    pipe.precision_lines=True
    return pipe,restore(group,refs[9],geom)


def direct():
    pipe,empty=station()
    frames=pipe.rx.frames
    meta,raw=shot.take(pipe)
    require(meta.get("ok"),str(meta)[:110])
    v=meta["shots"]["rigid"]
    require(shot.valid(v) and raw is frames[-1]["raw"] and v["frame"]==meta["frame"]==m.identity(frames[-1])
        and v["key"]==meta["key"]==dash.tag(frames[-1]) and
        v["consensus"]["samples"]==list(map(m.identity,frames)) and
        max(abs(np.array(v["box"]["dims"])/[168,94,106]-1))<.01,"frozen pair")
    def reject(key):
        a,p=shot.take(pipe)
        require(a==dict(ok=False,why=key) and p is None,str(a)[:120])
    def changed(i,key,**updates):
        f=frames[i]
        frames[i]=dict(f,**updates)
        try:reject(key)
        finally:frames[i]=f
    changed(6,"discontinuity",frame_id=frames[7]["frame_id"])
    changed(3,"profile_change",calib_id=0)
    changed(3,"invalid raw frame",crc32=0)
    changed(4,"detached plane",left=frames[6]["left"])
    changed(2,"locator_error",certificate=dict(frames[2]["certificate"],loc_error=True))
    empty.update(frame_id=frames[2]["frame_id"])
    empty["certificate"].update(tick=frames[2]["certificate"]["tick"])
    changed(2,"moved_surface",**empty)
    latest=pipe.latest
    pipe.latest=lambda:(pipe.rx.gen+1,*latest()[1:])
    reject("profile_change")
    pipe.latest=latest
    pipe.precision_lines=False
    reject("precise_unavailable")
    for key,bad in (("selection","carton_rigid"),("optical","none"),("samples",[]),
                   ("peak",np.inf),("disparity_px",.51),("vertex_px",2.01),
                   ("last_dims",[7.,2.,3.]),("capture_ms",0.),("checks",[])):
        test=dict(v,consensus=dict(v["consensus"],**{key:bad}))
        require(not shot.valid(test),"tampering "+key)
    for i in range(3):
        for key,value in (("depth_proof",{}),("solid",{}),("frame",{}),("exterior",[]),("visibility",{})):
            altered=deepcopy(v)
            altered["consensus"]["checks"][i][key]=value
            require(not shot.valid(altered),"invalid check "+key)
    require(not shot.valid(dict(v,inherited_dimensions=True)),"inherited")
    require(not shot.valid(dict(v,accuracy_verified=True)),"accuracy claim")
    print("PASS native proof, motion, crossed generation, timestamp and frame wraps, invalid inputs")


def browser():
    pipe,_=station()
    pipe.rx.t0=time.perf_counter()
    with dash.Server(pipe,0) as srv:
        require(srv.server_port!=18613,"port")
        page,mime=srv.assets["/"]
        srv.assets["/"]=(page.replace(b"<body ",b'<body data-test="precision" '),mime)
        t=threading.Thread(target=srv.serve_forever,daemon=True)
        t.start()
        try:
            subprocess.run(["node",Path(__file__).with_name("check_precision.cjs"),srv.origin],
                           check=True,timeout=70)
        finally:srv.shutdown();t.join(5)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--browser",action="store_true")
    if p.parse_args().browser:browser()
    else:direct()
