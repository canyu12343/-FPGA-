"""Procedural stereo charts for uncertainty / denoising research.

Only procedural L/R rasters enter. Never opens a live device or capture file.
Original VGA diagnostic GRID and the new CCL remain compiled in this exact
Verilated test core. Output planes in the cache are synthetic only.
"""
from component_sim_v10 import (verify,check,compute,ROOT,HERE,Path,OUT,sys,
                               sha,stamp,store,need,np,cv2,os,subprocess,json,struct,H,W)
from chart_test_v10 import (texture,X,Y,NEAR,FAR,smooth)
from geometry_v10 import vertical_fit as reg
import re,time
STUDIES=("normal","jump","weak","white","dark","scarce","bright","gain","thin","residual",
         "slanted","stair","shadows","unrelated","flat","normal_again")
SEEDS=(261,327,542)

def dims(case):
    return (299,332,100,369) if case=="thin" else (238,486,119,354)

def geometry(case):
    near,far=NEAR,FAR
    if case=="jump":near,far=18.25,12.125
    if case=="slanted":return 35.+(X-320.)*.045,9.+(X-320.)*.008
    if case=="stair":near,far=17.625,16.375
    return X*0+near,X*0+far

def planar(x,ref,eye):
    # Solve x_L = x_R + d(x_L) exactly for a planar affine disparity.
    slope=float((ref[0,-1]-ref[0,0])/(W-1))
    bias=float(ref[0,0])
    return (x+eye*bias)/(1.-eye*slope)

def where(x,y,case):
    x0,x1,y0,y1=dims(case)
    return (x>=x0)&(x<x1)&(y>=y0)&(y<y1)

def truth(case):
    u,t=geometry(case)
    front=where(X,Y,case)
    d=np.where(front,u,t)
    xr=X-d
    rx=planar(xr,u,1)
    invisible=(~front)&where(rx,Y,case)
    safety=(X>=101)&(X<W-14)&(Y>=14)&(Y<H-14)&(xr>=12)&(xr<W-14)
    valid=safety&(~invisible)
    k=np.ones((17,17),"u1")
    inner=cv2.erode(valid.astype("u1"),k)>0
    core=inner&((cv2.erode(front.astype("u1"),k)>0)|(cv2.dilate(front.astype("u1"),k)==0))
    return d,dict(core=core,front=core&front,rim=valid&~core,occluded=safety&invisible,all=valid)

def scene(case,seed,a):
    if case=="normal_again":case="normal"
    g=np.random.default_rng(seed)
    un,vn,uo,vo=[texture(g) for _ in range(4)]
    if case=="weak":vn=166.+(vn-102.)*.05
    if case=="white":vn[:]=183.
    if case=="flat":un[:]=vn[:]=100.
    vertical=a[0]+a[1]*(X/320.-1)+a[2]*(Y/240.-1)
    if case=="residual":vertical+=.65*np.sin(X*.019+Y*.014)
    near,far=geometry(case)
    left,right=[],[]
    for eye in (0,1):
        z=Y+vertical*eye
        u=planar(X,near,eye)
        f=planar(X,far,eye)
        def lookup(t,x):
            return cv2.remap(t,(x+8).astype("f"),(z+16).astype("f"),
                             cv2.INTER_CUBIC,borderMode=cv2.BORDER_REFLECT101)
        if case=="unrelated" and eye:
            # Avoid false evidence from a common foreground silhouette.
            clean=lookup(uo,X)
        else:
            clean=np.where(where(u,z,case),lookup(vn,u),lookup(un,f))
            if case=="unrelated":clean=lookup(un,X)
        if case=="dark":clean*=.06
        if case=="scarce":clean*=.24
        if case=="bright":clean*=2.1
        if case=="gain":clean=clean*(1.+.27*eye)+8.*eye
        if case=="shadows":clean*=.18+.82/(1.+np.exp(-(f-300.)/35.))
        noisy=clean+g.standard_normal(X.shape,dtype="f")*np.sqrt(1.6**2+.018*np.maximum(clean,0.))
        val=np.clip(np.rint(noisy),0,255).astype("u1")
        if eye:right=val
        else:left=val
    return left,right

def folder(n):
    need(re.fullmatch(r"optical_\d{8}_\d{6}_\d{6}",n),"synthetic cache id")
    d=ROOT/".sim_out/v10"/n
    need(d.resolve()==d,"redirected")
    return d

def identity(name,proof):
    d,p,cfg=verify(name)
    need(re.fullmatch(r"component_engine_\d{8}_\d{6}_\d{6}\.json",proof),"engine receipt")
    f=OUT/proof
    need(cfg==check(json.loads(f.read_bytes()),name),"simulation changed")
    return dict(engine=name,proof=proof,proof_hash=sha(f),binary=sha(p),controller=sha(Path(__file__)),
                synthetic=True,physical=False,stereo_only=True,
                generator=sha(HERE/"chart_test_v10.py"),reader=sha(HERE/"component_sim_v10.py"),
                shape=[W,H],grid=cfg["grid"]["grid"])

def run(name,proof):
    meta=identity(name,proof)
    d,p,cfg=verify(name)
    coeff=cfg["grid"]["coefficients"]
    cache=folder("optical_"+stamp())
    cache.mkdir()
    print(cache.name,flush=True)
    store(cache/"generation.json",meta)
    env=dict(os.environ,PATH="D:/computer/mingw64/bin;"+os.environ["PATH"])
    for seed in SEEDS:
        inputs=[scene(k,seed,coeff) for k in STUDIES]
        need(all(np.array_equal(t,u) for t,u in zip(inputs[0],inputs[-1])),"fixture")
        start=time.perf_counter()
        dat=b"".join(np.stack(g,axis=-1).tobytes() for g in inputs)
        stride=40+5*W*H
        raw=subprocess.run([p,"16","0"],input=dat,stdout=subprocess.PIPE,cwd=d,env=env,
                           timeout=1800,check=True).stdout
        need(raw.endswith(b"DRAINED") and len(raw)==len(STUDIES)*stride+7,"engine framing")
        result={}
        for j,(k,(l,r)) in enumerate(zip(STUDIES,inputs)):
            at=j*stride
            magic,i,t,stalls,fg,flags,num,big,crc,hits=struct.unpack_from("<10I",raw,at)
            need((magic,i)==(0x56314351,j) and t<895000 and not (stalls or flags),"pipeline integrity")
            frame=raw[at+40:at+stride]
            z=np.frombuffer(frame,"u1").reshape(H,W,5)
            q=z[:,:,0].astype("u2")+(z[:,:,1].astype("u2")<<8)
            need(compute(q)==dict(fg=fg,components=num,largest=big,crc=crc,hits=hits),"CCL")
            a=l.copy()
            a[-1,:]=0
            a[:,-1]=0
            b,_=reg.chart_inverse(r,coeff)
            need(np.array_equal(a,z[:,:,3]) and np.array_equal(b,z[:,:,4]),"grid")
            f=cache/f"{seed}_{k}.test"
            with f.open("xb") as fp:fp.write(frame)
            result[k]=dict(sha=sha(f),cycles=t,components=num)
        need(result["normal"]==result["normal_again"],"state leak")
        need(identity(name,proof)==meta,"inputs changed")
        store(cache/f"{seed}.json",dict(meta=meta,data=result))
        print(seed,len(result),round(time.perf_counter()-start,2),flush=True)
    print("PASS",cache.name)

def records(n,seeds=SEEDS):
    d=folder(n)
    meta=json.loads((d/"generation.json").read_bytes())
    need(meta==identity(meta["engine"],meta["proof"]),"stale engine")
    for seed in seeds:
        need(seed in SEEDS,"wrong development seed")
        r=json.loads((d/f"{seed}.json").read_bytes())
        need(r["meta"]==meta and len(r["data"])==len(STUDIES),"incomplete set")
        for k in STUDIES:
            f=d/f"{seed}_{k}.test"
            need(f.resolve()==f and sha(f)==r["data"][k]["sha"],"tamper")
            p=np.fromfile(f,"u1").reshape(H,W,5)
            yield seed,k,tuple(np.ascontiguousarray(p[:,:,i]) for i in (3,4))+(
                p[:,:,0].astype("u2")+(p[:,:,1].astype("u2")<<8),p[:,:,2].copy())

if __name__=="__main__":run(*sys.argv[1:])
