"""Independent synthetic optical-interface and sign checks. No live socket."""
from dev_pixels import np
from geometry_v11 import ribbon as r


def run():
    x=np.arange(-8.,55.,.5)
    dist,height,t=430.,110.,51.
    first=.3
    second=first+t*(height+first)/dist
    def image(clipped=False,lower=95.):
        cap=255. if clipped else 200.
        y=60+(cap-60)*r.ndtr((x-first)/1.03)+(lower-cap)*r.ndtr((x-second)/1.03)
        return np.broadcast_to(y,(81,len(x))).copy()
    valid=r.profile(x,image(),dist,height)
    assert not valid["issues"] and abs(valid["thickness_mm"]-t)<.01
    assert "clipped_crease" in r.profile(x,image(True),dist,height)["issues"]
    assert r.profile(x,image(lower=200.),dist,height)["issues"]
    bad=image()
    bad[:27]=np.roll(bad[:27],5,axis=1)
    assert "broken_crease" in r.profile(x,bad,dist,height)["issues"]
    geom=dict(issues=[],band_mm=[t-1,t+1],both=dict(h_px=second))
    assert not r.accept(geom,[valid,valid])
    assert "seam_parallax" in r.accept(geom,[valid,dict(valid,seam=second+3)])
    assert "independent_disagreement" in r.accept(geom,[valid,dict(valid,thickness_mm=t*3)])
    assert "eye_polarity" in r.accept(geom,[valid,dict(valid,contrast=45)])
    print("PASS two edges, single edge, clipping, print, stereo polarity, independent thickness")

if __name__=="__main__":run()
