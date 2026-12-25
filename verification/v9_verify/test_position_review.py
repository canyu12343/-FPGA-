"""Exercise U then O, stale results, V and the independent closed-session check."""
from test_observation_layers import examples,cv2,Dashboard,PointView,need_error,SIM,ply,np
from test_foreground import (Tasks,Session,Receiver,LiveSurface,receipt,json,Path,patch,freeze,
                             METHOD,verify,tempfile,ThreadPoolExecutor)
from position_review_v9 import review
from hashlib import sha256
from concurrent.futures import wait,Future
from types import SimpleNamespace
import sys


def session_copy(tmp,f,lock,expected):
    root=Path(tmp)
    lock.signature=["fixture"]*3
    s=Session(root,lock.profile,lock,"udp_gui",detector=METHOD)
    try:
        rx=Receiver(lock.profile)
        rx.receipts.append(receipt(f))
        rx.dec.counts["complete"]=1
        s.collect(rx)
        live=LiveSurface(lock,s)
        result=live.compute(f)
        with patch("contest_station_v9.time.perf_counter",return_value=1.01):
            action=live.publish(live.key_for(0,f),f,result)
        region=freeze(f,action,lock)
        with ThreadPoolExecutor(max_workers=1) as pool:
            jobs=Tasks(pool,s,lock)
            jobs.bind(0)
            jobs.export((f,None,region))
            jobs.export_job.result()
            jobs.poll(0,[f])
        s.finish(rx,1.1,"")
    finally:
        s.log.close()
        s.events.close()
    a=verify(root)
    assert a["foreground_exports"]==1 and a["models"]==a["accepted_boxes"]==0
    item=review(root)
    assert len(item["records"])==1 and item["records"][0]["decision"]==expected
    assert item["records"][0]["original_xyz_mm"]==region.location["xyz_mm"]
    assert verify(root)==a
    packet,=(root/region.name).glob("*.osc9")
    before=packet.read_bytes()
    try:
        packet.write_bytes(before[:-1]+bytes([before[-1]^4]))
        need_error(lambda:review(root),"foreground_files")
    finally:packet.write_bytes(before)
    assert verify(root)==a


def test(pool,group,i,f,lock,region,expected):
    v=PointView()
    dash=Dashboard(lock.cam)
    v.focus_samples(region.points,lock.cam)
    frozen=(f,None,region)
    draw=lambda:v.draw(f,dash,observed=region,simulation=True)
    old=draw()
    archive=ply(region.points)
    assert "复核" in v.toggle_panel(pool,frozen,lock,4)
    assert not wait([v.panel.pending[0]],timeout=120).not_done
    note=v.poll_panel(frozen,lock)
    if "reason" in expected:
        assert "不适用" in note and v.observation_mode==0 and np.array_equal(draw(),old)
        return 0
    assert "复核" in note and v.observation_mode==4
    actual=v.panel.preview
    result=actual.select(f,region,lock.cam)
    assert result==expected and np.array_equal(archive,ply(region.points))
    need_error(lambda:actual.select(dict(f),region,lock.cam),"different_display_input")
    need_error(lambda:actual.select(f,region,dict(lock.cam,fx=1.)),"different_foreground")
    image=draw()
    assert not np.array_equal(old,image)
    if group=="white" and "--example" in sys.argv:
        where=SIM.parents[1]/"verification/board_test_kit/results_v9/TRAIN_white_02_location.png"
        ok,data=cv2.imencode(".png",image)
        assert ok
        if not where.exists():
            with where.open("xb") as out:out.write(data.tobytes())
        assert np.array_equal(cv2.imread(str(where)),image)
        print(where,sha256(where.read_bytes()).hexdigest())
    v.toggle_panel(pool,frozen,lock,4)
    assert v.observation_mode==0 and np.array_equal(old,draw())
    pending=Future()
    pending.set_running_or_notify_cancel()
    v.toggle_panel(SimpleNamespace(submit=lambda *args:pending),frozen,lock,4)
    pending.set_result(actual)
    assert v.poll_panel(None,lock) is None and v.observation_mode==0
    v.toggle_panel(SimpleNamespace(submit=lambda *args:pending),frozen,lock,4)
    v.switch_observations(f,region,lock.cam)
    assert v.observation_mode==1 and v.poll_panel(frozen,lock) is None
    with tempfile.TemporaryDirectory(dir=SIM) as tmp:session_copy(tmp,f,lock,expected)
    print(group,i,region.location["xyz_mm"],result["xyz_mm"])
    return 1


def main():
    if not __debug__:raise RuntimeError("requires assertions")
    cv2.setNumThreads(1)
    index=SIM/"area_review_20261221_000131_579768/index.json"
    expected=json.loads(index.read_bytes())["results"]
    total=0
    with ThreadPoolExecutor(max_workers=1) as pool:
        for group in ("white","carton","near_vga","far_vga"):
            frames=examples(group)
            # In the far sequence frame 3 is a printed flat control.
            for _ in range(2 if group=="far_vga" else 3):
                i,f,lock,area=next(frames)
                ref=expected[f"wire_{group}_{i}.json"]
                total+=test(pool,group,i,f,lock,area,ref)
    assert total==3
    print("PASS 11 VGA registered protocol fixtures, 3 accepted frozen comparisons, V preserves original")


if __name__=="__main__":main()

