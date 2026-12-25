"""Non-live operator actions on actual VGA packets from the RTL fixture."""
from test_observation_layers import (examples,PointView,Dashboard,need_error,cv2,ply,np,SIM,patch,SimpleNamespace)
from panel_preview_v9 import compute,raster,measured
from concurrent.futures import ThreadPoolExecutor,Future,wait
from hashlib import sha256
import sys


def fixture(pool,i,frame,lock,area,write):
    frozen=(frame,None,area)
    cam=lock.cam
    cloud=PointView()
    dash=Dashboard(cam)
    cloud.focus_samples(area.points,cam)
    original=ply(area.points)
    draw=lambda:cloud.draw(frame,dash,simulation=True,observed=area)
    screen=draw()
    assert "U" in cloud.toggle_panel(pool,None,lock)
    assert "U" in cloud.toggle_panel(pool,(frame,object()),lock)
    assert "N" in cloud.toggle_panel(pool,frozen,lock)
    job=cloud.panel.pending[0]
    assert not wait([job],timeout=240).not_done
    job.result()
    assert "观察" in cloud.poll_panel(frozen,lock)
    assert cloud.observation_mode==3 and cloud.panel.pending is None
    seen=cloud.panel.preview
    v=seen.select(frame,area,cam)
    with np.load(SIM/"panel_points_20261220_232849_662715"/("wire_white_%d.npz"%i),allow_pickle=False) as previous:
        assert np.array_equal(v,previous["shared"])
    assert ply(area.points)==original
    other=draw()
    assert not np.array_equal(screen,other)
    if write and i==0:
        where=SIM.parents[1]/"verification/board_test_kit/results_v9/TRAIN_white_00_both.png"
        ok,data=cv2.imencode(".png",other)
        assert ok
        if not where.exists():
            with where.open("xb") as out:out.write(data.tobytes())
        assert np.array_equal(cv2.imread(str(where)),other)
        print(where,sha256(where.read_bytes()).hexdigest())
    need_error(lambda:seen.select(dict(frame),area,cam),"different_display_input")
    need_error(lambda:seen.select(frame,area,dict(cam,fy=1.)),"different_foreground")
    need_error(lambda:compute(dict(frame,left=255-frame["left"]),area,lock),"different_raster")
    need_error(lambda:compute(dict(frame,raw=frame["raw"][:-1]),area,lock),"missing_original")
    photos=raster(frame,area,lock)
    for key,reason in (("xyz","position"),("q","code"),("gray","code"),("conf","code"),("u","pixel")):
        t=v.copy()
        if key=="u":t[1]=t[0]
        else:t[key][0]=0 if key=="xyz" else int(t[key][0])^1
        t.setflags(write=False)
        need_error(lambda:measured(t,photos,cam),"bad_panel_"+reason)
    assert "返回" in cloud.toggle_panel(pool,frozen,lock)
    assert cloud.observation_mode==0 and cloud.panel.preview is None and np.array_equal(screen,draw())
    # The pending result can complete after a frame replacement, H, N, a
    # profile change, a link reset or a new window. It must never reappear.
    for action in ("release","model","reset","replace","profile","layer","cancel","weak","good"):
        pending=Future()
        pending.set_running_or_notify_cancel()
        standin=SimpleNamespace(submit=lambda *args:pending)
        cloud.toggle_panel(standin,frozen,lock)
        assert cloud.poll_panel(frozen,lock) is None
        src=frozen
        active=lock
        if action=="release":src=None
        if action=="model":src=(frame,object())
        if action=="reset":cloud.reset()
        if action=="replace":src=(dict(frame),None,area)
        if action=="profile":active=SimpleNamespace(cam=cam)
        if action=="layer":cloud.switch_observations(frame,area,cam)
        if action=="cancel":cloud.toggle_panel(standin,frozen,lock)
        if action=="weak":pending.set_exception(ValueError("weak_crease"))
        else:pending.set_result(seen)
        note=cloud.poll_panel(src,active)
        if action=="weak":assert "证据不足" in note
        elif action=="good":
            assert cloud.observation_mode==3
            cloud.switch_observations(frame,area,cam)
            assert cloud.observation_mode==1
        else:assert note is None
        assert cloud.observation_mode!=3 and cloud.panel.preview is None and cloud.panel.pending is None
        cloud.reset()
    assert original==ply(area.points)
    print(i,len(area.points),len(v),sha256(v.tobytes()).hexdigest(),flush=True)


def main():
    if not __debug__:raise RuntimeError("requires assertions")
    cv2.setNumThreads(1)
    with ThreadPoolExecutor(max_workers=1) as pool:
        items=list(examples())
        assert len(items)==3
        for args in items:fixture(pool,*args,"--example" in sys.argv)
    print("PASS common surfaces, only original codes and vertices, immutable export, expired results excluded")


if __name__=="__main__":main()

