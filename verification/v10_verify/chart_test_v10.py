"""Engineering charts with two known disparity planes. Synthetic inputs only.

Vary one nuisance at a time at fixed geometry. The simulator receives just the
two 8-bit eyes. Compute truth, support and occlusion statistics after the run.
No parameters learned from the desk, held-out data or private calibration.
"""
from chart_build_v10 import verify, need, sha, digest, Path, sys, json, ROOT
from train_io import cv2, np, store, OUT, stamp
from udp_contest_v9 import reliable
from geometry_v10.stream_dashboard import signed_support
import os, subprocess, struct, argparse
cv2.setNumThreads(1)
H,W=480,640
Y,X=np.mgrid[:H,:W].astype("f")
NEAR,FAR=62.375,11.75
SITES={
  "clean":{},
  "right_gain":{"right":1.25},
  "right_lift":{"offset":24.},
  "low":{"exposure":.25},
  "dark":{"exposure":.06},
  "hot":{"exposure":2.5},
  "row1":{"row":1.},
  "row15":{"row":1.5},
  "row25":{"row":2.5},
  "tilt":{"row":1.5,"tilt":1.},
  "mixed":{"row":1.5,"tilt":1.,"right":1.2,"exposure":.60},
  "low_texture":{"weak":True},
  "unrelated":{"independent":True},
  "flat":{"flat":True},
  "repeat":{}
}

def texture(rng):
    def wave(sig):
        v=cv2.GaussianBlur(rng.standard_normal((H+48,W+128),dtype="f"),(0,0),sig)
        return v/max(float(v.std()),.01)
    return np.clip(102.+22*wave(.85)+19*wave(3.)+25*wave(14.),5,238)

def patch(x,y):
    return (x>=238)&(x<486)&(y>=119)&(y<354)

def pair(seed,exposure=1.,right=1.,offset=0.,row=0.,tilt=0.,weak=False,flat=False,independent=False):
    g=np.random.default_rng(seed)
    board,front,other,otherfront=[texture(g) for _ in range(4)]
    if weak:front=167.+(front-102.)*.05
    if flat:board[:]=front[:]=100
    out=[]
    for j in (0,1):
        y=Y+j*(row+tilt*(X-320.)/320.)
        xx=X+j*NEAR
        def lookup(tex,x):
            return cv2.remap(tex,x+8,y+16,cv2.INTER_CUBIC,borderMode=cv2.BORDER_REFLECT101)
        if independent and j:board,front=other,otherfront
        v=np.where(patch(xx,y),lookup(front,xx),lookup(board,X+j*FAR))
        flux=v*exposure*(right if j else 1.)+(offset if j else 0.)
        # Fixed independent read noise plus a mild shot-noise term. This is
        # a controlled perturbation, not a fitted response of the OV5640.
        noise=g.standard_normal(v.shape,dtype="f")*np.sqrt(1.6**2+.018*np.maximum(flux,0.))
        out.append(np.clip(np.rint(flux+noise),0,255).astype('u1'))
    return out

def smooth(x):
    # [1 2 1] x [1 2 1], one rounding. For a prospective RTL front end.
    y=cv2.sepFilter2D(x,cv2.CV_16U,(1,2,1),(1,2,1),borderType=cv2.BORDER_REPLICATE)
    return ((y+8)>>4).astype('u1')

def payload(seed,blur):
    frames=[]
    pairs=[]
    for k,params in SITES.items():
        a,b=pair(seed,**params)
        if blur:a,b=smooth(a),smooth(b)
        prev=np.stack([a,b],axis=2).tobytes()
        pairs.append((a,b))
        frames.append(prev)
    need(frames[0]==frames[-1] and len(set(frames))==len(frames)-1,"fixture")
    return frames,pairs

def execute(sim,records):
    d,p=verify(sim)
    need(1<=len(records)<=16 and all(len(t)==2*H*W for t in records),"invalid input")
    env=dict(os.environ,PATH="D:/computer/mingw64/bin;"+os.environ["PATH"])
    r=subprocess.run([p,str(len(records))],input=b"".join(records),capture_output=True,cwd=d,env=env,timeout=1600)
    u=r.stdout
    size=24+3*H*W
    need(r.returncode==0 and u.endswith(b"DRAINED") and len(u)==size*len(records)+7,
         "chart failure "+str((r.returncode,len(u),r.stderr[-250:])))
    out=[]
    for i in range(len(records)):
        pos=i*size
        magic,index,cyc,stalls,fg,flags=struct.unpack_from("<6I",u,pos)
        need((magic,index)==(0x56313051,i) and cyc<1500000 and not stalls and flags<16,"pipeline")
        b=u[pos+24:pos+size]
        v=np.frombuffer(b,dtype='u1').reshape(H,W,3)
        q=v[:,:,0].astype('u2')+(v[:,:,1].astype('u2')<<8)
        c=v[:,:,2].copy()
        need(fg==int(((q>=64)&(q<=6080)).sum()),"CCL raw input")
        out.append((q,c,dict(cycles=cyc,flags=flags,fg=fg,hash=digest(b))))
    verify(sim)
    return out

def regions():
    # In the left view, background immediately to the LEFT of the nearer
    # rectangle is occluded in the right eye. Score it independently.
    inner=(X>=109)&(X<628)&(Y>=12)&(Y<468)
    front=patch(X,Y)
    occl=(~front)&patch(X+NEAR-FAR,Y)
    inside=lambda m:cv2.erode(m.astype("u1"),np.ones((17,17),"u1")).astype(bool)
    far=inner & inside(~(front|occl))
    near=inner & inside(front)
    return np.where(front,NEAR,FAR),dict(interior=far|near,near=near,far=far,
                                edge=inner&~(far|near|occl),occluded=inner&occl)

def rates(error,sel,reg,scored=True):
    t=int(reg.sum())
    k=sel&reg
    n=int(k.sum())
    m=dict(n=n,total=t,coverage=round(100*n/t,4))
    if not scored or not n:return m
    v=error[k]
    bad=int((v>1.).sum())
    return dict(m,bad1=bad,bad1_pct=round(100*bad/n,4),mae=round(float(v.mean()),5),
                p95=round(float(np.percentile(v,95)),5),ok1_pct=round(100*(n-bad)/t,4))

def report(items,pairs,records):
    gt,reg=regions()
    result={}
    for k,(q,c,x),(a,b),buf in zip(SITES,items,pairs,records):
        err=np.abs(q/64.-gt)
        r=reliable(q,c)
        layers=dict(reliable=r,zncc=r&((c&128)>0),overlay=signed_support(q,c))
        rates_by={}
        for l,mask in layers.items():
            need(not (mask&~r).any(),"unsupported")
            rates_by[l]={t:rates(err,mask,s,k not in ("flat","unrelated") and t!="occluded")
                          for t,s in reg.items()}
        result[k]=dict(x,means=[round(float(img.mean()),2) for img in (a,b)],input=digest(buf),stats=rates_by)
    need(result["clean"]==result["repeat"],"history")
    return result

def run(sim,seed,blur):
    d,p=verify(sim)
    need(seed in (41,42,43),"engineering seeds")
    frames,pairs=payload(seed,blur)
    rows=report(execute(sim,frames),pairs,frames)
    filename=OUT/("chart_"+str(seed)+("_blur_" if blur else "_raw_")+stamp()+".json")
    obj=dict(simulator=sim,manifest=sha(d/"manifest.json"),binary=sha(p),driver=sha(Path(__file__)),
           coverage_source=sha(ROOT/"software/host_pc/geometry_v10/stream_dashboard.py"),
           confidence=sha(ROOT/"software/host_pc/udp_contest_v9.py"),desk=False,synthetic=True,
           parameters=SITES,seed=seed,blur=blur,opencv=cv2.__version__,numpy=np.__version__,cases=rows)
    print(filename.name,store(filename,obj))
    for k,r in rows.items():
        m=r["stats"]
        print(k,r["means"],r["flags"],[(n,m[n]["interior"].get("ok1_pct"),m[n]["interior"]["coverage"])
                                    for n in ("reliable","overlay")])

if __name__=="__main__":
    ap=argparse.ArgumentParser()
    ap.add_argument("sim")
    ap.add_argument("--seed",type=int,default=41)
    ap.add_argument("--blur",action="store_true")
    a=ap.parse_args()
    run(a.sim,a.seed,a.blur)
