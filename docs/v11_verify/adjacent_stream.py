"""Uninterrupted E95 bench exercise, 42 exposures spanning two independent holds.

The only binary input for a camera is the analytic renderer in range_stream.
These sequences are engineering checks, not field tests or blind data.
"""
import types, argparse
from contextlib import contextmanager
from long_flight import check,N
import range_stream as wire
import burst_stream as sensor
from bus_verify import inputs,bus_geometry
from dev_pixels import Path, np, get, sha, cv2, require

# tag, long side, short side, height, camera elevation at the centre ray
# in units of object height, small yaw errors at the two snapshots, read noise.
ITEMS=(("print",172,89,100,.40,0.,0.,2.),
       ("white",188,95,108,.57,.3,-.4,2.),
       ("thin",168,53,81,.48,-.22,.24,4.),
       ("large",232,133,157,.62,.85,-.64,4.))
NEGATIVE=("repeat","empty","cut","square")
POS=len(ITEMS)*len(wire.DIST)
TOTAL=POS+len(NEGATIVE)
FIRST=8
LAST=N-1


def recipe(k):
    neg=None if k<POS else NEGATIVE[k-POS]
    tag,L,W,H,u,a,b,_=ITEMS[k%len(ITEMS) if not neg else 0]
    z=wire.DIST[k//len(ITEMS)] if not neg else 1000
    tilt=float(np.degrees(np.arcsin(u*H/z)))
    if neg=="square":W=L
    b+=90. if neg!="repeat" else 0.
    x1=15.
    x2=15.+(.48*z if neg=="cut" else 1.5*z/613.)
    for i in range(N):
        # The actuator is represented at four intermediate angles.
        # No solver may use transition exposures as a stationary hold.
        s=0 if i<=FIRST else 5 if i>=N-9 else 1+(i-FIRST-1)//6
        t=s/5.
        yield tag,s,(L,W,H,z,a*(1-t)+b*t,tilt,x1*(1-t)+x2*t,neg=="empty" and s>0)


def context(key):
    d,exe,meta=check(key)
    fmt,grid,cal,proof,_=inputs(d,exe,meta,False)
    source=dict(board=meta["run"],key=key,reference=proof,recipe=sha(Path(__file__)),
        common=sha(Path(wire.__file__)),camera_model=sha(Path(sensor.__file__)),
        generated_in_memory=True,physically_captured=False,frames=N,locator=sha(Path(bus_geometry.__file__)),
        numpy=np.__version__,opencv=cv2.__version__,epoch=fmt.wire.epoch,
        camera={k:fmt.cam[k] for k in ("fx","fy","cx","cy","baseline_mm","d_cx")})
    return d,exe,fmt,grid,cal,source


@contextmanager
def timing(k):
    # Use the existing renderer and batch verifier with local test bounds.
    # Keep the E95 logic, timestamp math, receiver and assertions unchanged.
    render=wire.fixture.canvas
    try:
        make=types.FunctionType(sensor.exposures.__code__,
            dict(sensor.exposures.__globals__,SHAPES=ITEMS),sensor.exposures.__name__)
        wire.fixture.canvas=make(3*(k+200))
        yield types.FunctionType(wire.batch.__code__,
            dict(wire.batch.__globals__,recipe=recipe,N=N,scene=bus_geometry),wire.batch.__name__)
    finally:wire.fixture.canvas=render


def run(key,name,groups):
    require(name.startswith("Front") and len(set(groups))==len(groups),"series")
    dest=wire.folder(name)
    dest.mkdir(parents=True,exist_ok=True)
    wire.mi.build()
    ctx=context(key)
    for k in groups:
        with timing(k) as batch:batch(dest,k,ctx)
    print("COMPLETE",name,groups)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("flight")
    p.add_argument("name")
    p.add_argument("--groups",nargs="+",type=int,choices=range(TOTAL),default=list(range(TOTAL)))
    args=p.parse_args()
    run(args.flight,args.name,args.groups)
