"""Controlled far walls and near obstacles. No photographs or target labels enter the DUT."""
from contextlib import contextmanager
import argparse,types
from adjacent_stream import wire,context as base,N,bus_geometry
from dev_pixels import Path,sha,cv2,np,require

# Infinite background wall followed by thin vertical cards. Each card has
# Z, centre (rectified pixels), physical width/height and surface appearance.
# They are ideal targets. No threshold, position or answer is sent to RTL.
def sequence():
    for depth in (385.,565.,745.,1090.,1750.,3000.):
        yield (depth,"print",())
    for z in (440.,875.,1550.):
        for material in ("print","plain"):
            for i,x in enumerate((84.,192.,320.,448.,576.)):
                yield (2430.,"print",((z,x,157.+34.*i,49.,70.,material),))
    yield (1880.,"flat",())
    yield (1830.,"bars",())
    yield (2510.,"print",((425.,192.,174.,59.,76.,"print"),(912.,448.,270.,62.,79.,"print")))
    yield (2100.,"print",((545.,311.,248.,9.,12.,"print"),))
    yield (1980.,"print",((514.,407.,215.,7.,195.,"plain"),))
    yield (2150.,"print",((487.,635.,208.,41.,57.,"print"),))


def texture(rng):
    grid=rng.standard_normal((768,768)).astype("f")
    a=cv2.GaussianBlur(grid,(0,0),.83)
    b=cv2.GaussianBlur(grid,(0,0),2.1)
    return .8*a/a.std()+.42*b/b.std()


def surface(X,Y,T,kind,offset,amplitude):
    if kind=="flat":return np.full(X.shape,offset,np.float32)
    if kind=="bars":return offset+45.*np.sign(np.sin(X*.16))
    if kind=="plain":amplitude*=.032
    value=cv2.remap(T,(X*.48+301.).astype("f"),(Y*.48+378.).astype("f"),
                    cv2.INTER_LINEAR,borderMode=cv2.BORDER_WRAP)
    return offset+amplitude*value


def rectified_rays(v):
    yy,xx=np.mgrid[:480,:640]
    uv=np.stack((xx,yy),axis=2).astype(float).reshape(-1,1,2)
    for k in "12":
        K,D,R=[np.asarray(v[key+k]) for key in "KDR"]
        xy=cv2.undistortPointsIter(uv,K,D,R,None,(cv2.TERM_CRITERIA_EPS|cv2.TERM_CRITERIA_MAX_ITER,
            32,1.e-12)).reshape(480,640,2)
        yield xy[...,0],xy[...,1]


def raw(cam,rays,spec,seed):
    z0,material,plates=spec
    rng=np.random.default_rng(seed)
    wall,card=texture(rng),texture(rng)
    result=np.empty((480,640,2),"u1")
    for i,(rx,ry) in enumerate(rays):
        origin=i*cam["baseline_mm"]
        field=surface(origin+rx*z0,ry*z0,wall,material,89.,26.)
        for z,u,v,w,h,style in sorted(plates,reverse=True):
            X=origin+rx*z-(u-cam["cx"])*z/cam["fx"]
            Y=ry*z-(v-cam["cy"])*z/cam["fy"]
            inside=(abs(X)<=w*.5)&(abs(Y)<=h*.5)
            value=surface(X,Y,card,style,180.,28.)
            field[inside]=value[inside]
        a=cv2.GaussianBlur(field,(5,5),.72)
        a*=1.-.014*i
        a+=rng.normal(0.,1.75,a.shape).astype("f")
        result[...,i]=np.clip(np.rint(a),0.,255.)
    return result


def context(key):
    d,exe,fmt,grid,cal,proof=base(key)
    source=dict(proof,hazard=sha(Path(__file__)),layout="wall-card-exercise")
    return d,exe,fmt,grid,cal,source


def recipe(k):
    require(k==0,"single prescribed stream")
    for i,s in enumerate(sequence()):yield "panel",i,(s,130092+i)


@contextmanager
def admission(cam,cal):
    original=wire.fixture.canvas
    rays=list(rectified_rays(cal))
    try:
        def render(v,tag):
            require(v is cal and tag=="near","generator identity")
            return raw(cam,rays,*wire.fixture.CASES[tag])
        wire.fixture.canvas=render
        yield types.FunctionType(wire.batch.__code__,dict(wire.batch.__globals__,
                     recipe=recipe,N=N,scene=bus_geometry),wire.batch.__name__)
    finally:wire.fixture.canvas=original


def run(key,name):
    require(name.startswith("Hazard") and len(list(sequence()))==N,"series")
    dest=wire.folder(name)
    dest.mkdir(exist_ok=True)
    wire.mi.build()
    ctx=context(key)
    with admission(ctx[2].cam,ctx[4]) as batch:batch(dest,0,ctx)
    print("COMPLETE",name)


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    cli.add_argument("flight")
    cli.add_argument("name")
    p=cli.parse_args()
    run(p.flight,p.name)
