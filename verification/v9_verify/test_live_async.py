"""Exercise real camera packet parsing and background jobs with temporary inputs only."""
from concurrent.futures import TimeoutError
from pathlib import Path
import threading
import sys,os
for k in ("MKL_NUM_THREADS","OPENBLAS_NUM_THREADS","OMP_NUM_THREADS"):os.environ[k]="1"
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/"software/host_pc"))
from workstation_v7 import Live,project,np,cv2
import live_tasks_v9 as tasks
from udp_v5 import pack_slice_v5

cv2.setNumThreads(1)
def refused(f,reason):
    try:f()
    except ValueError as exc:assert str(exc)==reason,str(exc)
    else:raise AssertionError(reason)


def send(live,fid,t,flags=0x70):
    for k in (1,3,2):
        for y in range(2):
            live.feed(pack_slice_v5(k,fid,123,y,0,bytes([k])*int(8 if k==3 else 4),
                                    4,2,6,flags),t)
    return live.get(t)


def finished(worker):
    worker.pending.result(timeout=20.)
    return worker.poll()


def main():
    intr=dict(fx=586.,fy=586.,cx=320.,cy=240.,baseline_mm=30.4,d_cx=0.)
    live=Live(dict(width=4,height=2,calib_id="temporary",rectified=True,cfg_epoch=123,**intr))
    f=send(live,0xfffffffe,0.)
    g=send(live,0xffffffff,.03)
    assert f["stream_generation"]==g["stream_generation"]
    g=send(live,0,.06)
    assert len(live.history)==3 and live.skipped==0
    s=send(live,1,.08,0xf0)
    assert s["stream_generation"]==1 and len(live.history)==1
    assert live.get(.8) is None
    t=send(live,2,.9)
    assert t["stream_generation"]==2 and len(live.history)==1
    t["disp_q"].fill(0)
    assert not project(t,dict(intr,d_cx=-8.))[1].any()
    rng=np.random.default_rng(27937)
    l=rng.integers(0,255,(480,640),dtype="uint8")
    q=np.full((480,640),1300,"uint16")
    burst=[(.03*j,dict(left=l,right=l,disp_q=q,frame_id=(0xfffffffd+j)&0xffffffff,
                      cfg_epoch=123,frac=6,flags=0x70)) for j in range(8)]
    now=.223
    assert tasks.select_frames(burst,"static",now)[3]["frame_id"]==0
    refused(lambda:tasks.select_frames(burst[:7],"desk",now),"need_complete_burst")
    refused(lambda:tasks.select_frames(burst,"measure",.90),"stale_burst")
    for key,val,err in [("cfg_epoch",122,"configuration_changed"),("flags",0xf0,"configuration_changed"),
                     ("frame_id",102,"nonconsecutive_burst")]:
        modified=list(burst)
        modified[2]=(.06,dict(modified[2][1],**{key:val}))
        refused(lambda:tasks.select_frames(modified,"static",now),err)
    called=threading.Event()
    wait=threading.Event()
    prior=np.array([0.,12.,9.])
    valid=dict(valid=True,fit=dict(accepted=True),L_mm=104.,W_mm=65.,H_mm=57.,plane_n=[0.,-.9,-.4])
    def hold(*args,**kwargs):
        called.set()
        if not wait.wait(timeout=5.):raise AssertionError("task did not yield")
        return prior
    worker=tasks.SnapshotWorker(intr,lambda *a,**kw:valid.copy())
    try:
        refused(lambda:worker.submit(burst,"measure",now),"empty_desk_required")
        with patch.object(tasks,"fit_empty_desk",hold):
            worker.submit(burst,"desk",now)
            assert called.wait(3.) and worker.poll() is None
            refused(lambda:worker.submit(burst,"desk",now),"measurement_busy")
            worker.invalidate()
            wait.set()
            assert finished(worker) is None and worker.prior is None
            worker.submit(burst,"desk",now)
            assert finished(worker).result["valid"]
            assert np.array_equal(worker.prior,prior)
        def check(left,right,disp,**kwargs):
            assert disp[3,3]==65535 and disp[5,6]==65535
            assert disp[55,140]==1300 and np.array_equal(l,left)
            return valid.copy()
        current=q.copy()
        current[3,3]=2400
        current[5,6]=65535
        burst[-1][1]["disp_q"]=current
        with patch.object(tasks,"check_desk",return_value=prior):
            worker.solver=check
            worker.submit(burst,"static",now)
            result=finished(worker)
            assert result.result["valid"] and result.frame["frame_id"]==4
            assert result.result["first_frame"]==0xfffffffd
            for patch_values,reason in [({"publishable":False},"solver_veto"),({"L_mm":np.nan},"invalid_dimensions")]:
                worker.solver=lambda *a,**kw:dict(valid,**patch_values)
                worker.submit(burst,"measure",now)
                assert finished(worker).result["reject_reason"]==reason
            worker.solver=lambda *a,**kw:valid.copy()
            worker.submit(burst,"measure",now)
            worker.pending.result(timeout=10)
            worker.invalidate()
            assert worker.poll() is None and worker.prior is None
        worker.prior=prior
        with patch.object(tasks,"check_desk",side_effect=ValueError("desk_moved_or_occluded")):
            worker.submit(burst,"measure",now)
            assert not finished(worker).result["valid"] and worker.prior is None
    finally:wait.set();worker.close()
    print("PASS UDP epoch/wrap, no stale result, static vote, stream restart, busy, publish veto, geometry and desk validity")


if __name__=="__main__":main()

