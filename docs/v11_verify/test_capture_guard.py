"""Small unilateral motion, capture gaps, and stale solve protection."""
from test_turn import target,compose,mg,config,rebind,np
from geometry_v11 import capture_guard
from dev_pixels import time


class Pipe:
    hz=30.
    closed=False
    def __init__(self,frames,after,geom):
        self.series,self.after,self.geom=frames,after,geom
        self.rx=self

    def read(self,t):
        return (3,[dict(f,seconds=t-(7-i)/30.) for i,f in enumerate(self.series)],self.hz,{})

    def latest(self):
        return (3,dict(self.after,seconds=time.perf_counter()),30.,{})


def record(cam,base,idx,transient=False):
    yy,xx=np.mgrid[:480,:640]
    img=(110.+30.*np.sin(xx*.4)+12.*np.cos(yy*.15)).astype("u1")
    other=img.copy()
    if transient:other[120:139,251:283]=235
    f=compose(cam,base["disp_q"],base["conf"],img,other)
    return dict(f,frame_id=idx,certificate=dict(f["certificate"],tick=idx*899517))


def check():
    cam=mg.FrameGeometry(rebind(config()))
    base=target(cam,44,33,110)[0]
    seq=[record(cam,base,i) for i in range(110,118)]
    pipe=Pipe(seq,record(cam,base,120),cam)
    b=capture_guard.Bench(pipe)
    res,raw=b.take("empty","")
    assert res["ok"] and raw is None and res["capture"]["first"]["id"]==110
    assert res["capture"]["last"]["id"]==117 and not b.owner.endpoint and b.back is not None
    pipe.after=record(cam,base,121,True)
    res,_=b.take("empty","")
    assert res==dict(ok=False,why="moved_surface") and b.back is None and not b.owner.endpoint
    pipe.series[4]=record(cam,base,114,True)
    pipe.after=record(cam,base,122)
    for cap,key in ((b,"empty"),(capture_guard.Adjacent(pipe),"front")):
        res,_=cap.take(key,"")
        assert res==dict(ok=False,why="moved_surface") and not cap.owner.endpoint
    pipe.series[-1]=pipe.series[-2]
    res,_=b.take("empty","")
    assert res==dict(ok=False,why="discontinuity") and b.owner.begin is None
    print("PASS exact receipt, change during exposure or computation, disjoint stale/gap checks")


if __name__=="__main__":check()
