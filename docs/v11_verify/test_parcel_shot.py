"""Synthetic VGA only. Exercise 8-frame identity, motion, refit, and UI."""
from test_station import mg,rebind,config,compose,dash,threading,Path,subprocess
from test_parcel_kernel import scene,native,require,cv2,np
from geometry_v11 import parcel_shot as shot,parcel_route,measure as m
import argparse,time


class Receiver:
    failure=""
    closed=False
    gen=1

    def __init__(self,frames):
        self.frames=frames

    def read(self,now):
        shift=int(30.*(now-self.t0)) if hasattr(self,"t0") else 0
        ring=[]
        for j,f in enumerate(self.frames):
            c=f["certificate"]
            tick=(c["tick"]+shift*899517)&0xffffffffffffffff
            ring.append(dict(f,seconds=now-(7-j)/30.,frame_id=(f["frame_id"]+shift)&0xffffffff,
                             certificate=dict(c,tick=tick)))
        return self.gen,ring,30.,dict(complete=8+shift)


def setup():
    cv2.setNumThreads(1)
    require(native.attach(),"build parcel kernel")
    geom=mg.FrameGeometry(rebind(config()))
    def build(raw):
        return compose(geom,*[np.ascontiguousarray(raw[k]) for k in ["disp_q","conf","left","right"]])
    cam=m.camera(geom)
    raw=scene(cam)
    frames=[]
    for i in range(8):
        x=raw.copy()
        x["left"][50,50]+=i
        x["disp_q"][180:310,260:390]+=i%3
        frames.append(build(x))
        frames[i].update(frame_id=(i-3)&0xffffffff)
        frames[i]["certificate"].update(tick=(i*899517-2000000)&0xffffffffffffffff)
    rx=Receiver(frames)
    pipe=dash.Pipeline(rx,geom,methods=())
    pipe.hz=30.
    pipe.cartons=True
    pipe.parcel_solver=parcel_route.solve
    return pipe,build,raw


def fails(fn,why):
    try:fn()
    except m.NUMERIC as err:
        require(str(err)==why,str(err)+" != "+why)
        return
    raise AssertionError("not rejected "+why)


def direct():
    pipe,build,im=setup()
    frames=pipe.rx.frames
    endpoint,raw=shot.take(pipe)
    require(endpoint.get("ok"),str(endpoint)[:100])
    result=endpoint['shots']['rigid']
    box=result["box"]
    require(raw is frames[-1]["raw"] and result["key"]==dash.tag(frames[-1]) and
            result["frame"]==endpoint["frame"]==m.identity(frames[-1]) and
            result["consensus"]["samples"]==list(map(m.identity,frames)) and
            result["consensus"]["indices"]==list(range(8)) and
            result["lid"]["rear_cells"]>=2 and result["consensus"]["selected_proof"]["cells"]>=4 and
            not (result["single_frame"] or result["inherited_dimensions"] or result["accuracy_verified"]) and
            max(abs(np.array(box["dims"])-[157,83,114]))<3.,"identity or geometry")

    def rejected(cause):
        meta,raw=shot.take(pipe)
        require(not raw and meta==dict(ok=False,why=cause),str(meta)[:110])
    def changed(i,reason,**updates):
        prev=frames[i]
        frames[i]=dict(prev,**updates)
        try:rejected(reason)
        finally:frames[i]=prev

    changed(4,"profile_change",calib_id=0)
    changed(3,"discontinuity",frame_id=frames[2]["frame_id"])
    changed(1,"invalid raw frame",crc32=0)
    changed(3,"detached plane",left=frames[4]["left"])
    changed(5,"locator_error",certificate=dict(frames[5]["certificate"],loc_error=True))
    a=im.copy()
    a["conf"]=0
    absent=build(a)
    absent.update(frame_id=frames[-1]["frame_id"])
    absent["certificate"].update(tick=frames[-1]["certificate"]["tick"])
    changed(7,"missing_last_model",**absent)
    prev=frames[3]
    ghost=build(scene(m.camera(pipe.geom),fill="empty"))
    ghost.update(frame_id=prev["frame_id"])
    ghost["certificate"].update(tick=prev["certificate"]["tick"])
    changed(3,"moved_surface",**ghost)
    latest=pipe.latest
    pipe.latest=lambda:(pipe.rx.gen+1,*latest()[1:])
    rejected("profile_change")
    pipe.latest=latest
    pipe.parcel_solver=None
    rejected("carton_unavailable")

    # Six fits must form one clique, not just overlap via the endpoint.
    def shift(d):
        return {k:(np.array(box[k])+[d,0.]).tolist() for k in ("left","right")}
    require(shot.consensus([box]*5+[None,None,box])==[0,1,2,3,4,7],"six votes")
    fails(lambda:shot.consensus([box]*7+[None]),"missing_last_model")
    fails(lambda:shot.consensus([box]*4+[None]*3+[box]),"few_cartons")
    fails(lambda:shot.consensus([shift(-1.6),shift(1.6)]+[box]*6),"ambiguous_consensus")
    fails(lambda:shot.consensus([shift(-1.6)]*3+[shift(1.6)]*3+[box]*2),"unstable_carton")
    print("PASS rigid 8 frame refit, exact endpoint, sequence and clock wraps, visibility, clique and motion vetoes")


def browser():
    pipe,*_=setup()
    # Static scene, fresh synthetic exposures. The UI must still expire a
    # repeated timestamp and may never rely on a paused browser clock.
    pipe.rx.t0=time.perf_counter()
    with dash.Server(pipe,0) as srv:
        require(srv.server_port!=18613,"port")
        page,mime=srv.assets["/"]
        srv.assets["/"]=(page.replace(b"<body ",b'<body data-test="static" '),mime)
        t=threading.Thread(target=srv.serve_forever,daemon=True)
        t.start()
        try:
            subprocess.run(["node",Path(__file__).with_name("check_consensus.cjs"),srv.origin,
                          "carton"],check=True,timeout=65)
        finally:srv.shutdown();t.join(4)


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    cli.add_argument("--browser",action="store_true")
    if cli.parse_args().browser:browser()
    else:direct()
