"""Confirm that all three point view modes are subsets of the same frozen raw frame."""
from test_foreground import (SIM,inputs,decode,protocol,SimpleNamespace,np,LiveSurface,freeze,patch,Dashboard,
                             PointView,ply,need_error)
from observation_layers_v9 import inspect
from object_wire import VIEWS
from workstation_depth_v9 import cv2


def examples(group="white"):
    src=SIM/"objects_20261220_190040_397456"/group
    roster=inputs()
    for j,(i,raw) in enumerate(zip(VIEWS[group],decode(src,roster,group),strict=True),1):
        # Only the in-memory fixture is assigned a calibration ID.
        assert not raw["calib_id"]
        p=protocol.Profile(640,480,44,raw["cfg_epoch"],bool(raw["flags"]&16))
        f=dict(raw,calib_id=44,flags=p.flags|1,seconds=1.,generation=0,raw=(src/f"core_{j}.raw").read_bytes())
        lock=SimpleNamespace(cam=roster[group,i]["cam"],profile=p,check=lambda:None)
        live=LiveSurface(lock,SimpleNamespace(action=lambda _:None))
        r=live.compute(f)
        assert r["found"]
        with patch("contest_station_v9.time.perf_counter",return_value=1.010):
            loc=live.publish(live.key_for(0,f),f,r)
        yield i,f,lock,freeze(f,loc,lock)


def run():
    if not __debug__:raise RuntimeError("requires assertions")
    cv2.setNumThreads(1)
    total=0
    for i,f,lock,r in examples():
        view=PointView()
        dash=Dashboard(lock.cam)
        base=ply(r.points)
        view.focus_samples(r.points,lock.cam)
        draw=lambda:view.draw(f,dash,simulation=True,observed=r)
        first=draw()
        view.switch_observations(f,r,lock.cam)
        a=view.observation_layers
        dense,weak=a.select(f,r,lock.cam,1)
        assert np.array_equal(dense[~weak],r.points) and not dense.flags.writeable
        y,x=dense["v"],dense["u"]
        assert all(np.array_equal(dense[k],f[field][y,x]) for k,field in
                   [("q","disp_q"),("gray","left"),("conf","conf")])
        assert np.all(protocol.reliable(dense["q"],dense["conf"]))
        assert len(set(zip(y,x)))==len(dense)
        assert not np.array_equal(first,draw())
        view.switch_observations(f,r,lock.cam)
        stable,none=a.select(f,r,lock.cam,2)
        assert none is None and not stable.flags.writeable
        assert set(map(bytes,stable))<=set(map(bytes,r.points))
        assert draw().shape==first.shape
        view.switch_observations(f,r,lock.cam)
        assert view.observation_mode==0 and np.array_equal(first,draw()) and base==ply(r.points)
        need_error(lambda:a.select(dict(f),r,lock.cam,1),"different_display_input")
        need_error(lambda:a.select(f,r,dict(lock.cam,fx=1),2),"different_foreground")
        need_error(lambda:a.select(f,r,lock.cam,-1),"unknown_display_layer")
        need_error(lambda:inspect(dict(f,raw=f["raw"][1:]),r,lock.cam),"missing_original")
        need_error(lambda:inspect(dict(f,right=255-f["right"]),r,lock.cam),"different_raster")
        view.reset()
        assert view.observation_layers is None and view.observation_mode==0
        total+=int(weak.sum())
        print(i,len(r.points),len(dense),len(stable))
    assert total>0
    print("PASS display layers only. Published foreground identical, weak pixels",total)


if __name__=="__main__":run()
