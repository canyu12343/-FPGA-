"""Compare integrated side refinement with the independent profile and proof paths."""
from test_parcel_shot import setup,shot,m,np,require,scene
from geometry_v11 import crease_native as cpu,field_window,carton_now,parcel_native as base
from test_parcel_kernel import metadata


def reject(func):
    try:func()
    except (ValueError,RuntimeError):return
    raise AssertionError("unsafe input accepted")


def run():
    pipe,builder,_=setup()
    assert cpu.attach()
    tick=[20.]
    api=pipe.parcel_solver=shot.Exposures(crease=True,clock=lambda:tick[0])
    cam=m.camera(pipe.geom)
    frames=pipe.rx.frames
    common=dict(cam=cam,loc_ok=True,loc_error=False,dim=False,rx_generation=pipe.rx.gen)
    old=shot.solve(frames,pipe.geom,source=api,gen=pipe.rx.gen)
    for frame in frames:
        tick[0]+=1./30.
        result=api(dict(common,frame=m.identity(frame)),frame["raw"])
        require(result["engine"]=="native_crease" and
                field_window.crease_proof(result.get("edges")),"not corrected")
    item,raw=shot.take(pipe)
    current=item["shots"]["rigid"]
    votes=current["consensus"]
    require(raw is frames[-1]["raw"] and old["box"]==current["box"] and
        votes["shared"]==votes["corrected"]==8 and votes["solver"]=="native_crease","mixed evidence")
    tick[0]+=.125
    mixed=shot.solve(frames,pipe.geom,source=api,gen=pipe.rx.gen)
    require(0<mixed["consensus"]["shared"]<8 and
            mixed["box"]==old["box"],"freshly recomputed fits disagree")
    # Re-evaluate the former side-silhouette counterexample. Disable Q6 on the
    # side without altering a brightness sample. A large shift then loses proof.
    meta=metadata()
    cam=meta["cam"]
    spec=dict(dist=1000.,center=11.5,dims=(161.,114.,99.),yaw=18.,pitch=21.,
              desk=1000.*np.tan(np.radians(21.))+.45*99.)
    a=scene(cam,**spec)
    buf=a.tobytes()
    before=base.analyze(meta,buf,5)
    after=cpu.camera(meta,buf)
    require(abs(before["box"]["dims"][0]-161.)>20. and
            abs(after["box"]["dims"][0]-161.)<.6 and field_window.crease_proof(after["edges"]),
            "failed to distinguish rear silhouette")
    pts=np.array(after["box"]["corners"])
    s=after["edges"][0]["support"]
    require(s["wins"]>24 and s["bands"]==4,"missing side samples")
    for key in ("bands","wins","available"):
        test=dict(s);test[key]=0
        require(not field_window.crease_proof([dict(after["edges"][0],support=test),after["edges"][1]]),
                "accepted invalid wall "+key)
    a["conf"]=0
    reject(lambda:cpu.profile.depth_side(pts,carton_now.decoded(a.tobytes()),cam,0))
    reject(lambda:cpu.confirm(a.tobytes(),cam,pts))
    require(not cpu.camera(meta,a.tobytes()).get("box"),"model from brightness alone")
    reject(lambda:cpu.integrated(buf[:-7],cam))
    reject(lambda:cpu.integrated(buf,dict(cam,fx=float("nan"))))
    reject(lambda:cpu.confirm(buf,cam,np.ones((8,3))))
    require(cpu.camera(dict(meta,dim=True),buf)["reason"]=="dim","explained away illumination")
    print("PASS static/live agreement, 8 exact samples, side wall, missing Q6, changed proof and input guards")


if __name__=="__main__":run()
