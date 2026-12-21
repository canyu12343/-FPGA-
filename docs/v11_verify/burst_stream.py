"""Independent noise before rectification and matching, through the compiled board path.

Controlled VGA engineering tests. No captured image input or blind data.
A batch of ten contains two consecutive eight-frame windows with motion
and one stationary interval. Only the generator and scorer receive labels.
"""
import types
from contextlib import contextmanager
import range_stream as stream
from range_stream import DIST,require,Path,sha,folder,identity,mi,argparse,np,fixture

# Each setup has its own table, with a blank and two distinct yaw angles.
# The values specify challenges, not a fit to measured camera noise.
SHAPES=(
    ("print",168.,94.,106.,21.,-27.,37.,-18.,2.0),
    ("white",186.,87.,97.,28.,32.,-34.,12.,2.0),
    ("thin",162.,55.,79.,32.,-23.,42.,-12.,4.0),
    ("large",218.,125.,137.,18.,34.,-12.,24.,4.0))
CASES=len(DIST)*len(SHAPES)
COUNT=3*CASES


def recipe(group):
    entry,mode=divmod(group,3)
    z=DIST[entry//len(SHAPES)]
    tag,L,W,H,pitch,t0,t1,offset,read=SHAPES[entry%len(SHAPES)]
    for i in range(10):
        yaw=t1 if mode==2 else t0
        x=offset*z/613.
        empty=mode==0
        if i==0:
            # One small displacement before the stationary sequence, or
            # the object which has just been taken away from the table.
            if not empty:x+=1.6*z/613.
            empty=False
        if i==9:
            if mode==2:
                yaw+=12.
                x-=3.*z/613.
            else:empty=not empty
        yield tag,mode,(L,W,H,z,yaw,pitch,x,empty)


class Atlas:
    """Keep the same material texture. Defer the fixture's sensor read noise."""
    class Random:
        def __init__(self,seed):
            self.standard_normal=np.random.default_rng(seed).standard_normal
        def normal(self,offset,sigma,shape):
            require(offset==0. and sigma==1.45,"unexpected noise")
            return np.zeros(shape,"f")
    random=types.SimpleNamespace(default_rng=Random)
    def __getattr__(self,key):
        return getattr(np,key)


def exposures(group):
    raw=fixture.canvas
    renderer=types.FunctionType(raw.__code__,dict(raw.__globals__,np=Atlas()),raw.__name__)
    draws=np.random.default_rng(793101+group)
    bank={}
    sigma=SHAPES[(group//3)%len(SHAPES)][-1]
    def render(camera,label):
        key=(label,fixture.CASES[label])
        if key not in bank:
            bank[key]=renderer(camera,label).astype("f")
        src=bank[key]
        # Add independent, signal-dependent shot noise and read noise in
        # each eye, plus a small common brightness fluctuation.
        dev=np.sqrt(sigma*sigma+.018*src)
        x=src*(1.+draws.uniform(-.006,.006))+dev*draws.standard_normal(src.shape,dtype="f")
        return np.clip(np.rint(x),0,255).astype("u1")
    return render


def context(key):
    d,exe,fmt,grid,calib,source=identity(key)
    return d,exe,fmt,grid,calib,dict(source,family="noisy_bursts",layout=sha(Path(__file__)),
           numpy=np.__version__,opencv=stream.cv2.__version__)


@contextmanager
def projection(group):
    fn,canvas=stream.recipe,fixture.canvas
    try:
        stream.recipe=recipe
        fixture.canvas=exposures(group)
        yield
    finally:
        stream.recipe=fn
        fixture.canvas=canvas


def run(key,series,groups):
    require(series.startswith("Burst") and len(set(groups))==len(groups),"series")
    dest=folder(series)
    dest.mkdir(parents=True,exist_ok=True)
    mi.build()
    env=context(key)
    for i in groups:
        with projection(i):stream.batch(dest,i,env)
    print("BURST",series,groups,flush=True)


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    cli.add_argument("flight")
    cli.add_argument("series")
    cli.add_argument("--groups",nargs="+",type=int,choices=range(COUNT),default=list(range(COUNT)))
    a=cli.parse_args()
    run(a.flight,a.series,a.groups)
