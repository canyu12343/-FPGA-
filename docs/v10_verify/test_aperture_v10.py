"""Exact masks, cost, luma, SOF, EOL and the three added valid stages."""
from train_io import ROOT,SIM,OUT,sys,sha,store,stamp,Path,np,require
from aperture_stage_v10 import make,digest,HERE,RTL,REF,QUEUE
from aperture_v10 import codes,MODES,prod
import subprocess,os

BIN=Path("D:/cerc01/oss-cad-suite/bin")
TB=HERE/"tb_aperture_v10.v"
def write(p,values):
    with p.open("x",encoding="ascii") as f:
        for v in values:print(format(v,"x"),file=f)

def packed(arr,D,mode):
    l,r,vl,vr=arr
    a,b=codes(l,vl,mode)
    x,y=codes(r,vr,mode)
    cost=prod._cost_u6_v6(l,r,a,x,b,y,D,True)
    for j,i in np.ndindex(l.shape):
        head=((j==0 and i==0)<<2)|((i==l.shape[1]-1)<<1)|int(b[j,i])
        word=(head<<8)|int(l[j,i])
        c=cost[j,i]
        mask=sum((1<<k) for k,n in enumerate(c) if n!=63)
        value=sum(int(n)<<(6*k) for k,n in enumerate(c))
        yield (word<<(7*D))+(mask<<(6*D))+value

def schedule(W,H,D,S,mode):
    g=np.random.default_rng(20247+S)
    stim=[0,0,1<<21]
    want=[]
    for j in range(6):
        l,r=g.integers(0,256,size=(2,H,W),dtype="u1")
        vl=np.ones_like(l)
        vr=np.ones_like(r)
        if j==1:
            vl[2,7]=0
            vr[8,16]=0
            vr[:,0]=0
        if j==2:
            l.fill(255)
            r.fill(0)
        if j==3:
            l[:,0::2]=0
            r[:,1::2]=255
        for y,x in np.ndindex(l.shape):
            if (x or y) and j in (1,3):
                stim.extend([1<<21]*int(g.integers(0,3)))
            if j or x or y:stim.extend([1<<21]*(S-1))
            h=(48|((x==0 and y==0)<<3)|((x==W-1)<<2)|(int(vl[y,x])<<1)|int(vr[y,x]))
            stim.append((h<<16)|(int(l[y,x])<<8)|int(r[y,x]))
        want.extend(packed((l,r,vl,vr),D,mode))
        if j==3:stim.extend([1<<21]*S)
        if j==4:stim.extend([1<<21]*(S*(3*W+2)))
        if j in (1,2,5):
            stim.extend([1<<21]*(2*S*(3*W+3)+24))
            if j==2:stim.extend([0,0,1<<21])
    return stim,want

def check(d,mode,W,H,D,S):
    base=d/f"m{mode}_{D}_{S}"
    base.mkdir()
    (base/"core.v").write_bytes(make(mode))
    inp,ref=schedule(W,H,D,S,mode)
    write(base/"in.hex",inp)
    write(base/"out.hex",ref)
    params=dict(W=W,H=H,D=D,S=S,C=len(inp),N=len(ref))
    opts=[f"-Ptb_aperture_v10.{k}={v}" for k,v in params.items()]
    env=dict(os.environ,PATH=os.pathsep.join((str(BIN),str(BIN.parent/"lib"),os.environ["PATH"])))
    log=[]
    for cmd in ([BIN/"iverilog.exe","-g2012","-s","tb_aperture_v10",*opts,"-o","tb.vvp",TB,"core.v"],
                [BIN/"vvp.exe","tb.vvp"]):
        p=subprocess.run(cmd,cwd=base,env=env,stdin=subprocess.DEVNULL,capture_output=True,timeout=200)
        log.append((p.stdout+p.stderr).decode("utf8","replace"))
        if p.returncode:print(cmd[0].name,p.returncode,log[-1],flush=True)
        require(p.returncode==0,"test failed")
    require("PASS pixels=" in log[1] and not log[0].strip(),"compiler messages "+log[0][:300])
    print(mode,log[1].splitlines()[0],flush=True)
    return dict(mode=mode,params=params,files={k:sha(base/k) for k in ("in.hex","out.hex","core.v")},log=log)

def run():
    d=SIM/("census_rtl_"+stamp())
    d.mkdir()
    print(d.name,flush=True)
    first=sha(REF)
    records=[]
    for i in range(len(MODES)):
        records.append(check(d,i,34,13,12,1))
        records.append(check(d,i,101,12,96,2))
    require(first==sha(REF),"input changed")
    result=dict(whole_pipeline=False,reference=first,rtl=sha(RTL),queue=sha(QUEUE),tb=sha(TB),trials=records,
            dependencies={k:sha(HERE/k) for k in ("aperture_stage_v10.py","aperture_v10.py",Path(__file__).name)})
    print("PASS",store(OUT/(d.name+".json"),result))
if __name__=="__main__":run()
