"""Overlay must belong to the latest complete frame. No camera required."""
from dev_pixels import np
from geometry_v11.live_roi import stable,compatible,proposal

def make(i,x=200,depth=540,tick=None,found=True,error=False,**changes):
    a=dict(tick=(895000*i)&((1<<64)-1) if tick is None else tick,found=found,loc_ok=True,loc_error=error,
           x0=x,y0=110,x1=x+100,y1=235,z_mm=depth)
    frame=dict(cfg_epoch=94,calib_id=304,flags=13,generation=1,width=640,height=480,
               frame_id=i&0xffffffff,certificate=a)
    return dict(frame,**changes)


def test():
    a,b,c=make(1),make(2,215),make(3,402)
    assert not stable([]) and not stable([a]) and stable([a,b])
    assert not stable([a,b,c]) and stable([b,c,make(4,211)])
    assert stable([b,c,make(4,390)])
    assert stable([make(-1),make(0)])
    assert not stable([a,make(2,203,320)])
    for v in [make(2,x=570),make(2,error=True),make(2,found=False),make(2,tick=34),
              make(2,calib_id=147),make(2,generation=4),make(3),make(2,cfg_epoch=92)]:
        assert not stable([a,v])
    assert not stable([a,make(2,cfg_epoch=93),make(3)])
    assert proposal(b)==(215,110,316,236,540)
    print("PASS same-frame agreement, disagreement, disappearance, movement, gaps, wraps, profile, depth")

if __name__=="__main__":test()
