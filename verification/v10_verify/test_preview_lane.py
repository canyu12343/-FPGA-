"""Deterministic scheduling and raw-payload tests, no hardware or clock sleeps."""
from train_io import np,require
from test_observation_layers import examples
from geometry_v10.preview_lane import PreviewLane,sample_id,STALE
from concurrent.futures import Future,ThreadPoolExecutor
from types import SimpleNamespace

class Deferred:
    def __init__(self):self.todo=[]
    def submit(self,fun,*args):
        require(not self.todo,"backlog")
        f=Future()
        self.todo.append((f,fun,args))
        return f
    def run(self):
        f,fun,args=self.todo.pop()
        try:f.set_result(fun(*args))
        except Exception as exc:f.set_exception(exc)

def refuse(fn,reason):
    try:fn()
    except ValueError as exc:
        require(reason in str(exc),f"unexpected failure {exc}")
        return
    raise AssertionError(reason)

def main():
    _,first,lock,_=next(examples())
    require(abs(first["dline"])<=1 and first["calib_id"],"fixture")
    def frame(i,gen=0):
        return dict(first,seconds=1.+i*.02,generation=gen,frame_id=first["frame_id"]+i,
                    certificate=dict(first["certificate"],tick=first["certificate"]["tick"]+540000*i))
    pool=Deferred()
    refuse(lambda:PreviewLane(None,pool),"calibration_required")
    lane=PreviewLane(lock,pool)
    f=frame(0)
    refuse(lambda:lane.poll(0,[dict(f,calib_id=0)],1.),"wrong_profile")
    refuse(lambda:lane.poll(0,[dict(f,dline=2)],1.),"out_of_sync")
    refuse(lambda:lane.poll(0,[dict(f,certificate=dict(f["certificate"],dt_cyc=200000))],1.),"out_of_sync")
    refuse(lambda:lane.poll(0,[f,frame(1,1)],1.03),"mixed_generation")
    # A stale ndarray view must not be trusted instead of the sealed payload.
    badview=dict(f,left=np.zeros_like(f["left"]))
    require(lane.poll(0,[badview],1.) is None,"early")
    for i in range(1,6):
        require(lane.poll(0,[frame(i)],1.+i*.02) is None,"early")
    require(lane.stats["submitted"]==1 and len(pool.todo)==1,"unbounded")
    pool.run()
    view,event=lane.poll(0,[frame(6)],1.13)
    require(event["frame_key"]==sample_id(f) and event["found"] and np.array_equal(view,first["left"]) and
            not np.array_equal(view,badview["left"]) and not view.flags.writeable and
            not event["field_verified"] and "dimensions_mm" not in event,"wrong observation")
    require(lane.stats["submitted"]==2 and len(pool.todo)==1 and lane.busy[2][1]==sample_id(frame(6)),"skipped_latest")
    pool.run()
    require(lane.poll(1,[frame(7,1)],1.17) is None and lane.stats["cancelled"]==1,"receiver reset")
    pool.run()
    require(lane.poll(1,[frame(8,2)],1.18) is None and lane.stats["cancelled"]==2,"wire generation")
    pool.run()
    require(lane.poll(1,[frame(25,2)],1.51) is None and lane.stats["expired"]==1,"expired")
    pool.run()
    require(lane.poll(1,[],1.52) is None and lane.stats["cancelled"]==3,"disconnect")
    require(lane.poll(1,[frame(25,2)],1.51+STALE) is None and not pool.todo,"stale reload")
    lane.poll(1,[frame(26,2)],1.53)
    refuse(lambda:lane.poll(1,[frame(25,2)],1.54),"receiver_order")
    pool.run()
    require(lane.poll(1,[frame(27,2)],1.56) is None,"old result")
    pool.run()
    require(lane.poll(1,[frame(27,2)],1.57)[1]["frame_key"]==sample_id(frame(27,2)),"lost result")
    require(lane.poll(1,[frame(27,2)],1.58) is None and not pool.todo,"duplicate")
    tampered=dict(frame(28,2),raw=b"x"+f["raw"][1:])
    if tampered["raw"]==f["raw"]:tampered["raw"]=b"y"+f["raw"][1:]
    lane.poll(1,[tampered],1.59)
    pool.run()
    refuse(lambda:lane.poll(1,[tampered],1.60),"missing_original")
    lane.close()
    refuse(lambda:lane.poll(1,[],1.61),"lane_closed")
    with ThreadPoolExecutor(max_workers=1) as pool:
        live=PreviewLane(lock,pool)
        live.poll(4,[f],1.01)
        live.busy[0].result(timeout=10)
        a=live.poll(4,[f],1.02)
        require(a[1]["position"]==event["position"] and a[1]["receiver_epoch"]==4,"thread drift")
        live.close()
    print("PASS generation, stale, latest, no backlog, key, CRC, calibration, skew, measured XYZ, worker",dict(lane.stats))

if __name__=="__main__":main()
