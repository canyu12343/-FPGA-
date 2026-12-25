"""Two true z-buffer samples, cursor misses, Q6 code sensitivity, U + Y + V session."""
from test_foreground import (frame,verify,Tasks,Session,Receiver,LiveSurface,receipt,json,np,Path,
    patch,freeze,ply,Dashboard,PointView,need_error,METHOD,tempfile,ThreadPoolExecutor,SIM)
from workstation_depth_v9 import cv2
from visible_span_v9 import measure,get_point,verify_span
import math,sys
from hashlib import sha256


def select(view,dash,f,location):
    view.focus_samples(location.points,dash.cam)
    frozen=f,None,location
    draw=lambda:view.draw(f,dash,observed=location,simulation=True)
    earlier=draw()
    ui=view.caliper
    assert "请先" in ui.toggle(None,dash.cam,0)
    assert "请先" in ui.toggle(frozen,dash.cam,1)
    assert "右键" in ui.toggle(frozen,dash.cam,0)
    pic=draw()
    assert not np.array_equal(earlier,pic) and ui.sprite.shape==(638,1232)
    def click(x,y):view.mouse(cv2.EVENT_RBUTTONDOWN,int(x)+24,int(y)+77,0,None)
    click(18,30)
    assert not ui.indices and ui.message
    def nearest(x,y):
        iy,ix=np.nonzero(ui.sprite>=0)
        j=np.argmin((ix-x)**2+(iy-y)**2)
        return int(ix[j]),int(iy[j])
    points=[]
    for j,(x,y) in enumerate(((435,228),(804,378))):
        x,y=nearest(x,y)
        expected=int(ui.sprite[y,x])
        points.append(expected)
        click(x,y)
        assert ui.indices==points
        if not j:
            click(x,y)
            assert ui.indices==points and not ui.pending
            draw()
    image=draw()
    action,=ui.pop(frozen,dash.cam,0)
    assert not ui.pending and not ui.pop(frozen,dash.cam,0)
    assert action is ui.result and action["automatic"] is False
    raw=location.points
    cam=dash.cam
    assert action["points"]==list(map(get_point,raw[points]))
    assert math.isclose(action["direct_mm"],np.linalg.norm(raw["xyz"][points[1]]-raw["xyz"][points[0]]),
                        abs_tol=.00015)
    verify_span(action,f,cam,raw)
    def ref(t,step):
        u,v,code,_=t
        z=64.*cam["fx"]*cam["baseline_mm"]/(code+step-64.*cam["d_cx"])
        return np.array([(u-cam["cx"])*z/cam["fx"],(v-cam["cy"])*z/cam["fy"],z])
    a,b=action["points"]
    dif=max(abs(float(np.linalg.norm(ref(a,i)-ref(b,j)))-action["direct_mm"]) for i in range(-1,2)
        for j in range(-1,2))
    assert abs(action["change_one_code_mm"]-dif)<1.e-8
    need_error(lambda:verify_span(dict(action,direct_mm=12.),f,cam),"span_arithmetic")
    need_error(lambda:measure(location.key,cam,a,a),"same_span_pixel")
    need_error(lambda:measure(location.key,cam,a,[*b[:3],b[3]|16]),"span_endpoint")
    need_error(lambda:measure(location.key,cam,a,[*b[:2],6144,b[3]]),"span_endpoint")
    need_error(lambda:verify_span(action,dict(f,generation=2),cam),"span_source")
    need_error(lambda:verify_span(action,f,cam,np.delete(raw,points[0])),"span_membership")
    view.turn(1.33,-.1)
    assert not np.array_equal(image,draw()) and ui.result==action
    click(*nearest(417,311))
    assert len(ui.indices)==1 and not ui.result
    view.switch_observations(f,location,cam)
    assert not ui.active and not ui.indices and not ui.pending
    view.focus_samples(raw,cam)
    assert np.array_equal(earlier,draw())
    ui.toggle(frozen,cam,0)
    draw()
    assert not ui.layer(dict(f),location,cam,0) and not ui.active
    if "--example" in sys.argv:
        out=SIM.parents[1]/"verification/board_test_kit/results_v9/TRAIN_011_span.png"
        ok,buf=cv2.imencode(".png",image)
        assert ok
        if not out.exists():
            with out.open("xb") as fp:fp.write(buf.tobytes())
        assert np.array_equal(image,cv2.imread(str(out)))
        print(out,sha256(out.read_bytes()).hexdigest())
    return action


def check_saved(keep,changed=False):
    f,lock=frame()
    with tempfile.TemporaryDirectory(dir=SIM) as tmp:
        root=Path(tmp)
        session=Session(root,lock.profile,lock,"udp_gui",detector=METHOD)
        try:
            rx=Receiver(lock.profile)
            rx.receipts.append(receipt(f))
            rx.dec.counts["complete"]=1
            session.collect(rx)
            live=LiveSurface(lock,session)
            result=live.compute(f)
            with patch("contest_station_v9.time.perf_counter",return_value=1.01):
                ev=live.publish(live.key_for(0,f),f,result)
            region=freeze(f,ev,lock)
            raw=ply(region.points)
            action=select(PointView(),Dashboard(lock.cam),f,region)
            assert raw==ply(region.points)
            print("Endpoint measurements",action["points"],action["direct_mm"],action["change_one_code_mm"])
            if changed:
                a,b=action["points"]
                b[2]+=1
                action=measure(region.key,lock.cam,a,b)
            if keep:
                with ThreadPoolExecutor(max_workers=1) as pool:
                    jobs=Tasks(pool,session,lock)
                    jobs.bind(0)
                    jobs.export((f,None,region))
                    jobs.export_job.result()
                    jobs.poll(0,[f])
            session.action(action)
            session.finish(rx,1.1,"")
        finally:
            session.log.close()
            session.events.close()
        if changed:
            need_error(lambda:verify(root),"span_membership")
        else:
            audit=verify(root)
            assert audit["manual_spans"]==1 and audit["spans_checked_against_pixels"]==int(keep)
            assert audit["accepted_boxes"]==audit["box_attempts"]==0


if __name__=="__main__":
    cv2.setNumThreads(1)
    check_saved(False)
    check_saved(True)
    check_saved(True,True)
    print("PASS visible point selection, independent Q6 perturbation, saved/unsaved sessions, altered raw endpoint")

