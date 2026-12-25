"""Independent optical controls, without a board socket or field labels."""
from test_turn import mg,config,rebind,target
from geometry_v11 import front_fit as ff
from dev_pixels import np


def refusal(frames,cam):
    try:ff.take(frames,cam)
    except ValueError as e:return str(e)
    raise AssertionError("expected optical refusal")


def run():
    cam=mg.FrameGeometry(rebind(config()))
    first=target(cam,146,88,100)
    last=target(cam,72,88,400)
    a,b=ff.take(first,cam),ff.take(last,cam)
    res=ff.turn.pair(a,b,ff.m.camera(cam),same_upright_adjacent=True)
    assert max(abs(np.asarray(res["box"]["dims"])-[146.,72.,88.]))<.05
    assert abs(res["box"]["xyz"][2]-667.)<.05
    f=last[-1]
    # Simulate a printed rectangle on a larger plane. The appearance
    # is identical, the native exterior depths contradict the silhouette.
    data=ff.m.planes(f)
    front=np.full_like(data[2],1920)
    flat=(*data[:2],front,data[3])
    zero=(*data[:2],data[2],np.zeros_like(data[3]))
    missing=(data[0],np.full_like(data[1],88),*data[2:])
    for suspect in (flat,zero,missing):
        try:ff.solve(suspect,ff.m.camera(cam))
        except ValueError:pass
        else:raise AssertionError("unsupported geometry")
    assert refusal([*first[:-1],last[-1]],cam)=="discontinuity"
    print("PASS calibrated optical spans, zero support, own-plane print, one eye missing, sequence change")


if __name__=="__main__":run()
