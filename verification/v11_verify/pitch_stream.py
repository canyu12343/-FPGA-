"""Independent engineering sweep of exposed top faces at unknown camera pitch.

No camera files or live socket. Uses the calibrated E93 Verilator build.
The renderer alone applies the metric dimensions. One batch contains the
same ten fixtures as other inclinations and is not a new blind dataset.
"""
import range_stream as stream
from range_stream import (fixture,require,sha,Path,folder,identity,mi,np,argparse)
from contextlib import contextmanager

# Length, depth, height, box centre Z, yaw, lateral offset, texture.
# Chosen design range spans thin, squat, tall and nearly cube-shaped parcels.
OBJECTS=((118,32,91,430,0,12,True),(163,80,105,540,-3,18,True),
         (151,46,53,470,2,40,False),(100,90,100,420,0,8,False),
         (209,105,120,660,4,-32,True),(90,42,152,460,0,17,True),
         (179,49,76,880,0,-8,False),(232,139,187,1050,-2,9,True),
         (114,141,108,550,3,-6,True),(125,62,69,420,24,14,True))
BANDS=(-1.0,1.5,3.5,6.,11.,21.)


def recipe(n):
    for L,W,H,Z,yaw,offset,printed in OBJECTS:
        # Elevation above the grazing angle, computed before forming rays.
        tilt=float(np.degrees(np.arcsin(H/(2.*Z)))+BANDS[n])
        yield ("print" if printed else "white",0,(L,W,H,Z,yaw,tilt,offset,False))


def context(key):
    d,exe,fmt,grid,calib,source=identity(key)
    return d,exe,fmt,grid,calib,dict(source,family="elevation",layout=sha(Path(__file__)))


@contextmanager
def projection():
    # Local to this process. The independently hashed range code stays intact.
    prev=stream.recipe
    try:
        stream.recipe=recipe
        yield
    finally:stream.recipe=prev


def run(name,tag,groups):
    require(tag.startswith("Pitch") and len(groups)==len(set(groups)),"use a unique Pitch run")
    dest=folder(tag)
    dest.mkdir(exist_ok=True,parents=True)
    mi.build()
    env=context(name)
    with projection():
        for n in groups:stream.batch(dest,n,env)
    print("COMPLETED",tag,groups,flush=True)


if __name__=="__main__":
    ap=argparse.ArgumentParser()
    ap.add_argument("binary")
    ap.add_argument("series")
    ap.add_argument("--groups",nargs="+",type=int,choices=range(len(BANDS)),default=list(range(len(BANDS))))
    a=ap.parse_args()
    run(a.binary,a.series,a.groups)
