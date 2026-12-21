"""Render *only* an empty stage in the same Parcel3D train camera rig.

The optical solver has no import of this renderer or access to its metadata.
The virtual support plane is the one used to place each training carton.
Do not derive any reference image from the filled view, mask or disparities.
"""
from train_io import ROOT,SIM,np,cv2,store,get,stamp,sha,Path,require,sys
from train_proposals import PACK,roster,DESIGN,INPUTS
from placement_matrix import pattern,rgb_luma,box
import placement_matrix as studio
import re,hashlib
VIEWS=8

def empty(meta,eye,trial,i):
    cam=meta["cam"]
    w,h=meta["size"]
    f=cam["fx"]
    cx=cam["cx"]-eye*cam["d_cx"]
    cy=cam["cy"]+eye*meta["epiy"]
    offset=eye*cam["baseline_mm"]
    basis,_,_,height=box(meta)
    n=basis[2]
    yy,xx=np.indices((h,w),dtype="f")
    x,y=(xx-cx)/f,(yy-cy)/f
    inv_ground=-(float(n[1])*y+float(n[2]))/float(height)
    far=1./6000.
    depth=(1./np.maximum(inv_ground,far)).astype("f")
    u=x*depth+offset
    v=float(n[1])*(-depth)+float(n[2])*(y*depth)
    tex=np.random.default_rng(meta["seed"]).standard_normal((512,512),dtype="f")
    board=112.+25.*pattern(tex,u,v,6.)+14.*pattern(tex,u,v,25.)
    raster=np.where(inv_ground>far,board,79.+14.*pattern(tex,u,y*depth,27.))
    b=cv2.GaussianBlur(raster,(9,9),meta["blur"])*(1.+.08*x-.04*y)*(meta["gain"] if eye else 1.)
    # This reference uses a new sensor realization and a different exposure.
    # No rendering noise seed is reused from the object image.
    rng=np.random.default_rng(7733163+19*i+eye+67291*int(trial=="drift"))
    if trial=="drift":
        du,dv=rng.uniform(-.6,.6,2)
        b=cv2.remap(b,(xx+du).astype("f"),(yy+dv).astype("f"),
             interpolation=cv2.INTER_CUBIC,borderMode=cv2.BORDER_REFLECT101)
    b=b*rng.uniform(.95,1.05)+rng.uniform(-3.,3.)
    total=np.zeros((h,w),np.uint16)
    for _ in range(VIEWS):
        total+=rgb_luma(b+rng.standard_normal(b.shape,dtype="f")*1.25).astype("u2")
    return total

def folder(n):
    require(re.fullmatch(r"bgtrain_\d{8}_\d{6}_\d{6}",n),"background run")
    t=SIM/n
    require(t==t.resolve(),"linked")
    return t

def recipe(trial):
    require(trial in ("tripod","drift"),"unsupported trial")
    return dict(solver_free=True,source="Parcel3D_train_only",physical=False,trial=trial,
          views=VIEWS,design=DESIGN,inputs=INPUTS,script=sha(Path(__file__)),optics=sha(Path(studio.__file__)))

def generate(trial):
    data=recipe(trial)
    rows=roster()
    require(len(rows)==160 and {v["index"] for v in rows}==set(range(80)),"train only")
    d=folder("bgtrain_"+stamp())
    d.mkdir()
    print(d.name,flush=True)
    assets={}
    for i,m in enumerate(get(PACK/"design.json")["training"]):
        pair=np.stack([empty(m,e,trial,i) for e in range(2)])
        target=d/f"empty_{i:03d}.bin"
        with target.open("xb") as f:f.write(pair.astype("<u2",copy=False).tobytes())
        assets[target.name]=sha(target)
        if i%10==9:print(i+1,flush=True)
    require(recipe(trial)==data and rows==roster() and len(assets)==80,"input drift")
    print("PASS",d.name,store(d/"summary.json",dict(data,assets=assets)))
if __name__=="__main__":generate(sys.argv[1])
