"""The end frame must be supported by the real FPGA. No files or network."""
from test_turn import target,compose,mg,config,rebind,rejects,np
from geometry_v11 import burst, fixed_session as fs


def validate():
    geom=mg.FrameGeometry(rebind(config()))
    views=target(geom,32,21,115)
    images,score=burst.guard(views,geom)
    assert score==0.
    for t in range(8):
        for eye in ("left","right"):
            seq=list(views)
            im=seq[t][eye].copy()
            im[:,270:370]=80
            v=seq[t]
            pair=dict(v,**{eye:im})
            z=compose(geom,v["disp_q"],v["conf"],pair["left"],pair["right"])
            seq[t]=dict(z,frame_id=v["frame_id"],certificate=dict(z["certificate"],tick=v["certificate"]["tick"]))
            # This transient disappears under a frame-wide percentage.
            fs.observe(seq,geom)
            rejects(lambda:burst.guard(seq,geom),"moved_surface")
    rejects(lambda:burst.guard(views[:-1],geom),"eight_native_frames_required")
    rejects(lambda:burst.guard(views[:-1]+views[:1],geom),"discontinuity")
    seq=[*views[:-1],dict(views[-1],generation=4)]
    rejects(lambda:burst.guard(seq,geom),"profile_change")
    # Only the last-covered sample population may support a reported point.
    samples=[]
    for i,v in enumerate(views):
        q,c=v["disp_q"].copy(),v["conf"].copy()
        q[81,70:80]=np.uint16(986+i)
        if i==7:
            c[81,70]=0
            q[81,71]=1280
        if i<3:c[81,72]=0
        if i<2:c[81,73]=0
        samples.append(dict(v,disp_q=q,conf=c))
    for light in (False,True):
        for depth in (False,True):
            x=burst.observed(samples,images,light=light,depth=depth)
            assert all(not v.flags.writeable for v in x)
            if depth:
                assert (x[2][81,70:75]==[65535,65535,65535,991,990]).all()
                assert (x[3][81,70:73]==0).all()
            else:
                assert np.array_equal(samples[-1]["disp_q"],x[2])
    print("PASS 16 endpoint/interior one-eye changes, stale ID, altered profile, Q6 support and median")


if __name__=="__main__":validate()
