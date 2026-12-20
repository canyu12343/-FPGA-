"""Synthesize an additional empty-desk observation at the TRAIN view only.

Camera pose is needed by the renderer, never by measure(). Static desk pair,
same optics, independent shot noise, slightly different black level and gain.
The unmodified frozen/blind runner does not import this file.
"""
from dev_cache import np,ctl,CACHE,sha,save,json,Path
import argparse
import cv2

REF=CACHE.parent/"empty_train"
ALLOWED=("texture","photo","near_vga")


def empty(group,r,idx):
    cam=r["cam"]
    H,W=(480,640) if group=="near_vga" else (720,1280)
    rays=ctl.rays_for((H,W),cam["fx"],cam["fy"],cam["cx"],cam["cy"])
    pitch=np.deg2rad(r["info"]["pitch"])
    n=np.array([0.,-np.cos(pitch),-np.sin(pitch)])
    distance=r["info"]["z"]*np.sin(pitch)+.5*r["info"]["truth"][2]
    inverse=-(rays@n)/distance
    z=np.divide(1.,inverse,out=np.zeros_like(inverse),where=inverse>0)
    if group=="photo":
        paper=np.random.default_rng(88371).normal(size=(1024,1024)).astype("f")
    pair=[]
    for eye in (0,1):
        X=rays[:,:,0]*z+eye*cam["baseline_mm"]
        Y=rays[:,:,1]*z
        if group=="photo":
            def field(scale):
                return cv2.remap(paper,((X+.13*z)/scale).astype("f"),((Y-.41*z)/scale).astype("f"),
                                 cv2.INTER_CUBIC,borderMode=cv2.BORDER_WRAP)
            bg=100.+31*field(5.)+16*field(13.)
            bg*=1.+.03*eye
        else:
            bg=82.+35*np.cos(.15*X-.35*Y)+38*np.sin(.37*X+.21*Y)
        bg=cv2.GaussianBlur(bg.astype("f"),(5,5),.65)
        rng=np.random.default_rng(710393+2*idx+eye)
        # Effective noise of a multi-frame empty capture. No object image enters the reference.
        bg=bg*rng.uniform(.975,1.025)+rng.uniform(-2.,2.)+rng.normal(0.,.65,bg.shape)
        pair.append(np.clip(np.rint(bg),0,255).astype("uint8"))
    return np.array(pair)


def write(group):
    if group not in ALLOWED:raise ValueError(group)
    f=CACHE/group/"cases.json"
    entries=json.loads(f.read_text())
    tc={scene for scene,_,_ in ctl.shapes()}
    assert entries["group"]==group and len(entries["rows"])==40
    out=REF/group
    out.mkdir(parents=True,exist_ok=False)
    hashes={}
    source=sha(Path(__file__))
    for i,r in enumerate(entries["rows"]):
        assert r["info"]["scene"] in tc
        pair=empty(group,r,i)
        path=out/f"empty_{i:03d}.npy"
        with path.open("xb") as writer:np.save(writer,pair,allow_pickle=False)
        hashes[path.name]=sha(path)
        if i%10==9:print(group,i+1,flush=True)
    assert source==sha(Path(__file__))
    save(out/"manifest.json",dict(renderer=source,origin=sha(f),hashes=hashes))


if __name__=="__main__":
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("groups",choices=ALLOWED,nargs="+")
    for group in ap.parse_args().groups:write(group)
