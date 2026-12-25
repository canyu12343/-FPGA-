"""Independent analytic checks for two front observations and the one-view veto."""
from test_station import mg,config,rebind,compose,m,dash,threading
from geometry_v11 import hull,turn,visible,anchored
from dev_pixels import np,time
from http.client import HTTPConnection
import json,struct


def target(cam,width,height,first,*,depth_mm=594):
    # Head on, 594 mm depth at f=594. Only the front is visible.
    # Units are chosen here in the image generator, never in a measurement.
    x,y=335-width//2,240-height//2
    q=np.full((480,640),960,"u2")
    support=np.s_[y:y+height,x:x+width]
    q[support]=np.uint16(np.rint(64*cam.cam["fx"]*cam.cam["baseline_mm"]/depth_mm))
    eyes=np.full((2,480,640),80,"u1")
    rng=np.random.default_rng(first)
    patch=rng.integers(156,207,(height,width),"u1")
    patch[:,0:3]=198
    patch[:,-3:]=198
    patch[:3]=192
    patch[-3:]=192
    for k in (0,1):
        i=x-k*30
        eyes[k,y:y+height,i:i+width]=patch
    f=compose(cam,q,np.full_like(q,130,"u1"),*eyes)
    return [dict(f,frame_id=j,certificate=dict(f["certificate"],tick=899517*j)) for j in range(first,first+8)]


def rejects(func,reason):
    try:func()
    except ValueError as exc:
        assert str(exc)==reason,(reason,str(exc))
        return
    raise AssertionError("expected rejection "+reason)


def optical():
    # Project edge endpoints directly from a pinhole model, independent of
    # the inverse implementation. The top front edge is 28px below the camera.
    F=np.array([575.,575.])
    D=np.array([28.,28.])
    A=np.array([92.,122.])
    L=224.
    x=np.linspace(1,L-1,225)
    for depth in [0.,40.,85.,146.]:
        h=28.*depth/575.
        data=[]
        for f,d,a in zip(F,D,A):
            u=np.array([0.,a*depth/(f+depth),L-(L-a)*depth/(f+depth),L])
            y=[h,(d+h)*f/(f+depth)-d,(d+h)*f/(f+depth)-d,h]
            data.append(np.interp(x,u,y))
        r=hull.fit((x,np.array(data),np.ones((2,len(x))),F,D,A,L,128.))
        assert abs(r["width_px"]-depth)<.40
        if depth==0:assert r["gain"]==0 and sum(r["corners"])==0
    print("PASS perspective breakpoints for hidden, thin and wider returns")


def paired(cam):
    a=target(cam,146,88,100)
    b=target(cam,72,88,400)
    s=turn.take(a,cam)
    t=turn.take(b,cam)
    params=m.camera(cam)
    def couple(first=s,second=t):return turn.pair(first,second,params,same_upright_adjacent=True)
    result=couple()
    assert np.max(abs(np.array(result["box"]["dims"])-[146.,72.,88.]))<.35
    assert abs(result["box"]["xyz"][2]-667.)<.15
    assert not result["single_frame"] and not result["accuracy_verified"]
    # A lid which projects beyond the front has to be removed from the
    # silhouette before determining the common vertical length.
    for record,span in [(s,72.),(t,146.)]:
        copy=dict(record)
        extra=62.*span/(594.+span)
        copy.update(xyz=[15.,106.-extra/2.,594.],rise=88.+extra)
        h,shift,adjustment=turn.vertical(copy,span,params)
        assert abs(h-88.)<1.e-6 and abs(adjustment-extra)<1.e-6
    rejects(lambda:turn.pair(s,t,params),"confirm_adjacent")
    rejects(lambda:couple(s,s),"duplicate_view")
    rejects(lambda:couple(s,dict(t,span=s["span"])),"similar_views")
    rejects(lambda:couple(s,dict(t,frame=dict(t["frame"],cal=42))),"different_profile")
    rejects(lambda:couple(s,dict(t,rise=115.)),"height_conflict")
    rejects(lambda:couple(s,dict(t,xyz=[15,30,594])),"different_support")
    rejects(lambda:couple(s,dict(t,xyz=[120,15,594])),"turn_to_front")
    rejects(lambda:turn.take(b[:6],cam),"eight_native_frames_required")
    rejects(lambda:turn.take(b[:5]+a[5:],cam),"discontinuity")
    q=a[0]["disp_q"]
    data=m.planes(a[0])
    ok=anchored.localize(data,params,cam.check(a[0])["proposal"])
    assert ok["surface"]["found"] and not ok["box"] and "plane" in ok
    assert not anchored.localize(data,params,None)["surface"]["found"]
    wrong=dict(x0=5,y0=10,x1=100,y1=100,z_mm=594)
    assert not anchored.localize(data,params,wrong)["surface"]["found"]
    flat=(*data[:2],np.full_like(q,1920),data[3])
    assert not visible.estimate(flat,params)["surface"]["found"]
    print("PASS measured pair",result["box"]["dims"],"mm, adjacency, duplicate and print veto")
    return a,b


class Memory:
    closed=False
    failure=""
    def __init__(self,frames):self.views=frames
    def read(self,now):
        return 1,[dict(f,seconds=now) for f in self.views],30.,dict(complete=8)


def web(cam,frames):
    a,b=frames
    scene=Memory(a)
    pipe=dash.Pipeline(scene,cam)
    with dash.Server(pipe,0) as server:
        t=threading.Thread(target=server.serve_forever,daemon=True)
        t.start()
        try:
            h=HTTPConnection("127.0.0.1",server.server_port,timeout=12)
            def post(url,token="",origin=None,code=200):
                h.request("POST",url,headers={"X-OmniStereo":"osc9-v11","Origin":origin or server.origin,
                                             "X-Observation":token})
                r=h.getresponse()
                assert r.status==code,(url,r.status)
                payload=r.read()
                if code!=200:return
                if r.getheader("Content-Type").startswith("application/json"):return json.loads(payload)
                n=struct.unpack_from("<I",payload)[0]
                return json.loads(payload[4:4+n]),payload[4+n:]
            post("/front",origin="http://reject.invalid",code=403)
            assert not post("/adjacent")["ok"]
            first=post("/front")
            assert first["ok"] and first["frame"]==107
            token=first["token"]
            assert not post("/adjacent","wrong")["ok"]
            pipe.pair.first=(token,time.perf_counter()-10,pipe.pair.first[2])
            assert post("/adjacent",token)["why"]=="duplicate_view"
            scene.views=b
            meta,raw=post("/adjacent",token)
            shot=meta["shots"]["rigid"]
            assert meta["key"]==shot["key"] and meta["frame"]["id"]==407 and raw==b[-1]["raw"]
            assert len(shot["observations"])==2 and not shot["single_frame"]
            assert not post("/adjacent",token)["ok"]
            h.close()
        finally:server.shutdown()
    print("PASS HTTP, two linked views, expired token, forced same-source bytes")


if __name__=="__main__":
    c=mg.FrameGeometry(rebind(config()))
    optical()
    views=paired(c)
    web(c,views)
