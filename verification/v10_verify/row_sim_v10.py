"""Pixel oracle for the actual VGA RTL grid, interpolation, and parity.

Two cadences must yield identical output, including flag counts. Exercise
a correct chart and a deliberately uncorrected chart. Save scalars only.
"""
from row_sim_build import verify,sha,digest,Path,sys,need,json,ROOT,HERE
from chart_test_v10 import (np,cv2,signed_support,reliable,regions,rates,patch,
                   texture,Y,X,NEAR,FAR,H,W,pair,OUT,stamp,store,os,subprocess,struct)
from geometry_v10 import vertical_fit as solver

def make(k,a):
    seed=201+k
    if k==2:return pair(seed)
    if k==3:return pair(seed,independent=True)
    g=np.random.default_rng(seed)
    board,front,_,_=[texture(g) for _ in range(4)]
    v=a[0]+a[1]*(X/320.-1.)+a[2]*(Y/240.-1.)
    left,right=[],[]
    for eye in range(2):
        y=Y+v*eye
        u=X+NEAR*eye
        def sample(tex,x):
            return cv2.remap(tex,x+8,y+16,cv2.INTER_CUBIC,borderMode=cv2.BORDER_REFLECT101)
        light=np.where(patch(u,y),sample(front,u),sample(board,X+eye*FAR))
        if k==1:light*=.60*(1.2 if eye else 1.)
        noise=g.standard_normal(X.shape,dtype="f")*np.sqrt(1.6**2+.018*np.maximum(light,0.))
        out=np.clip(np.rint(light+noise),0,255).astype("u1")
        if eye:right=out
        else:left=out
    return left,right

def predict(n,space,ids):
    d,p,cfg=verify(n)
    coeff=cfg["grid"]["coefficients"]
    imgs=[make(i,coeff) for i in ids]
    data=b"".join(np.stack(g,axis=2).tobytes() for g in imgs)
    env=dict(os.environ,PATH="D:/computer/mingw64/bin;"+os.environ["PATH"])
    r=subprocess.run([p,str(len(ids)),str(space)],input=data,capture_output=True,
                     cwd=d,env=env,timeout=1800)
    u=r.stdout
    stride=24+W*H*5
    need(r.returncode==0 and u.endswith(b"DRAINED") and len(u)==stride*len(ids)+7,
         "row engine failure "+str((r.returncode,len(u),r.stderr[-200:])))
    verify(n)
    gt,region=regions()
    rows=[]
    for j,(k,(left,right)) in enumerate(zip(ids,imgs)):
        pos=stride*j
        magic,index,t,stalls,fg,flags=struct.unpack_from("<6I",u,pos)
        need((magic,index)==(0x56313051,j) and t<1500000 and not stalls and flags<16,"pipeline failed")
        raw=u[pos+24:pos+stride]
        v=np.frombuffer(raw,dtype="u1").reshape(H,W,5)
        q=v[:,:,0].astype("u2")+(v[:,:,1].astype("u2")<<8)
        c=v[:,:,2].copy()
        need(fg==int(((q>=64)&(q<=6080)).sum()),"incorrect CCL input count")
        a=left.copy()
        a[-1,:]=0
        a[:,-1]=0
        b,valid=solver.chart_inverse(right,coeff)
        de_l=v[:,:,3].astype(int)-a
        de_r=v[:,:,4].astype(int)-b
        err=abs(q/64.-gt)
        scored=k!=3
        groups={"reliable":reliable(q,c),"overlay":signed_support(q,c)}
        row=dict(site=k,elapsed=t,stalls=stalls,flags=flags,fg=fg,sha=digest(raw),
                 left_diff=int(np.count_nonzero(de_l)),right_diff=int(np.count_nonzero(de_r)),
                 delta_max=int(np.max(abs(de_r))),legal_diff=int(np.count_nonzero(de_r[valid])),
                 invalid=int(np.count_nonzero(~valid)),valid_area=int(valid.sum()))
        for layer,sel in groups.items():
            row[layer]=rates(err,sel,region["interior"],scored)
        rows.append(row)
        print("CADENCE",space,row,flush=True)
    return rows

def check(data,n):
    d,p,cfg=verify(n)
    need(data["name"]==n and data["manifest"]==sha(d/"manifest.json") and data["binary"]==sha(p) and
         data["image"]==cfg["parent"] and data["controller"]==sha(Path(__file__)) and
         data["oracle"]==sha(Path(solver.__file__)) and data["fixture"]==sha(HERE/"chart_test_v10.py") and
         data["synthetic"] and not data["metric"],"changed proof")
    full,lines=data["full"],data["lines"]
    need([r["site"] for r in full]==[0,1,2,3,0] and [r["site"] for r in lines]==[0,1],"population")
    need(all(r["left_diff"]==r["right_diff"]==r["stalls"]==0 and
         r["valid_area"]+r["invalid"]==W*H for r in full+lines),"wrong row remap")
    need(full[0]==full[-1] and
         all(dict(a,elapsed=b["elapsed"])==b for a,b in zip(full,lines)),"cadence-dependent result")
    need(min(r["reliable"]["ok1_pct"] for r in full[:2])>=98.
         and full[2]["reliable"]["ok1_pct"]<full[0]["reliable"]["ok1_pct"] and
         full[3]["overlay"]["coverage"]<5.,"positive or negative control")
    return cfg

def run(n):
    d,p,cfg=verify(n)
    full=predict(n,0,[0,1,2,3,0])
    lines=predict(n,1829,[0,1])
    data=dict(name=n,manifest=sha(d/"manifest.json"),binary=sha(p),image=cfg["parent"],
              controller=sha(Path(__file__)),oracle=sha(Path(solver.__file__)),
              fixture=sha(HERE/"chart_test_v10.py"),synthetic=True,metric=False,full=full,lines=lines)
    out=OUT/("row_engine_"+stamp()+".json")
    print(out.name,store(out,data),flush=True)
    check(data,n)
    print("PASS exact remap, Q6, two input schedules, negative controls")

if __name__=="__main__":run(sys.argv[1])
