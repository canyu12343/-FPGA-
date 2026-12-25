"""Blind-to-solver controlled motion, disappearance and parcel substitution.

An analytic engineering exercise in fixed coordinates, not a training set
or an independent test population. Only this generator sees dimensions.
"""
from contextlib import contextmanager
import range_stream as stream
from range_stream import DIST,require,Path,sha,folder,identity,mi,argparse

# Two product shapes and material families with motion on a horizontal table.
# The camera does not move. Every batch starts cold. One pose per exposure.
def recipe(group):
    z=DIST[group//2]
    if group%2:
        tag="white"
        L,W,H=170.,83.,92.
        offset,yaw,pitch=-12.,-31.,23.
    else:
        tag="print"
        L,W,H=154.,88.,91.
        offset,yaw,pitch=14.,28.,30.
    for i in range(10):
        # Empty, seed, six consecutive views, different box, empty again.
        j=max(0,i-1)
        angle=yaw+j*(1.5 if yaw>0 else -1.5)
        x=(offset-j*2.8)*z/613.
        if i==8:
            yield ("print",3,(129.,61.,121.,z,-yaw,pitch,(offset+24)*z/613.,False))
        else:
            yield (tag,0 if i in (0,9) else (1 if i==1 else 2),
                   (L,W,H,z,angle,pitch,x,i in (0,9)))


def context(key):
    d,exe,fmt,grid,calib,source=identity(key)
    return d,exe,fmt,grid,calib,dict(source,family="movement",layout=sha(Path(__file__)))


@contextmanager
def projection():
    old=stream.recipe
    try:
        stream.recipe=recipe
        yield
    finally:stream.recipe=old


def run(key,series,groups):
    require(series.startswith("Move") and len(groups)==len(set(groups)),"series")
    dest=folder(series)
    dest.mkdir(exist_ok=True,parents=True)
    mi.build()
    env=context(key)
    with projection():
        for n in groups:stream.batch(dest,n,env)
    print("MOTION",series,groups,flush=True)


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    cli.add_argument("flight")
    cli.add_argument("series")
    cli.add_argument("--groups",nargs="+",type=int,choices=range(8),default=list(range(8)))
    a=cli.parse_args()
    run(a.flight,a.series,a.groups)
