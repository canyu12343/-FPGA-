"""Compare IPC results to every source exposure directly and after serialization."""
import argparse,time


def equivalent(label):
    from test_current_position import material,ui,require,np
    from geometry_v11 import area_worker as lane
    geom,frames,old=material("Range1",0,label)
    rx=object()
    demand=[]
    with lane.Pool(geom,2) as pool:
        pipeline=ui.Pipeline(rx,geom,methods=(),compiled=True,complement=True,pool=pool)
        def take():
            before=time.perf_counter()
            while not pool.ready(.01):require(time.perf_counter()-before<3.,"worker_timeout")
            j,a=pool.take()
            previous,ref=demand.pop(0)
            require(j==previous and a.pop("compute_ms")>0.,"capture order")
            ref.pop("ms")
            require(a==ref,"changed localization")
        for i,f in enumerate(frames):
            if not pool.free:take()
            pool.send(f,i)
            v=pipeline.review(1,f,"fast")
            demand.append((i,v))
        while demand:take()
        require(all(not np.ctypeslib.as_array(slot.buffer).any() for slot in pool.free),"uncleared")
        f=frames[0]
        for bad in (dict(f,crc32=f["crc32"]^1),dict(f,left=f["left"].copy()),dict(f,frac=4)):
            try:pool.send(bad,11)
            except ValueError:pass
            else:raise AssertionError("ingress mismatch")
        # Corruption of the worker payload is also rejected within the worker.
        forged={k:f[k] for k in lane.META}
        forged["crc32"]^=1
        try:lane.execute(f["raw"],forged,lane.Binding(geom))
        except ValueError:pass
        else:raise AssertionError("worker mismatch")
        require(len(pool.free)==2 and not pool.busy,"slot lost")
        pool.send(f,12)
        # Model a misrouted acknowledgement.
        slot=pool.busy[0][1]
        slot.task=(-2,slot.task[1],slot.task[2])
        try:pool.take()
        except RuntimeError:pass
        else:raise AssertionError("job token")
    print("PASS 10 parallel vs inline estimates, CRC/profile/plane checks, zeroing, dispatch order and token")


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("label")
    equivalent(p.parse_args().label)
