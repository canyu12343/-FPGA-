"""Physical VGA *simulation* with exact timing, masks, grid and full CCL oracle.

Only deterministic generated engineering charts are passed to the simulator.
Diagnostics are sealed independently of the TRAIN-mode material comparison.
"""
from build_aperture_v10 import verify,sha,digest,Path,need,sys,ROOT,HERE
from confidence_charts_v10 import (scene,STUDIES,reg,compute,OUT,stamp,store,subprocess,os,
           struct,np,cv2,H,W,json,truth)
from geometry_v10 import q6_regions
from udp_contest_v9 import reliable
from aperture_v10 import camera,MODES
from spatial_sweep_v10 import headroom
import time

def pins():
    files=[HERE/(k+".py") for k in ("confidence_charts_v10","chart_test_v10",
           "component_sim_v10","frontier_eval_v10","aperture_v10","spatial_sweep_v10")]
    files+=[Path(__file__),ROOT/"verification/sim_python/stereo_v6_golden.py",ROOT/"verification/sim_python/stereo_v5_golden.py",
            Path(reg.__file__)]
    return dict(rule=q6_regions.version(),modules={p.name:sha(p) for p in files})

def chart(case,a,b,q,c):
    expected,zones=truth(case)
    mask=q6_regions.select(q6_regions.observe(a,b,q,c))
    previous=reliable(q,c)
    out={}
    for key in ("all","rim","occluded"):
        subset=zones[key]
        error=abs(q[subset].astype(float)/64.-expected[subset])
        for policy,keep in (("raw",previous),("color",mask)):
            used=keep[subset]
            count=int(used.sum())
            g=dict(total=int(subset.sum()),selected=count)
            if key!="occluded" and case not in ("unrelated","flat"):
                g.update(pass1=int((used&(error<=1.)).sum()),wrong2=int((used&(error>2.)).sum()),
                         sum=float(error[used].sum()))
            out[key+"_"+policy]=g
    return out

def run(n,mode):
    need(mode in ("short","full","lines"),"study")
    d,exe,cfg=verify(n)
    rule=MODES[cfg["mode"]]
    start=time.perf_counter()
    keys={"short":("normal","flat","normal"),"lines":("normal","dark","thin","normal"),
          "full":STUDIES}[mode]
    provenance=pins()
    coeff=cfg["grid"]["coefficients"]
    stride=40+5*H*W
    space=1829 if mode=="lines" else 0
    print(n,mode,rule,flush=True)
    env=dict(os.environ,PATH="D:/computer/mingw64/bin;"+os.environ["PATH"])
    headroom()
    stim=b"".join(np.stack(scene(k,261,coeff),-1).tobytes() for k in keys)
    p=subprocess.run([exe,str(len(keys)),str(space)],cwd=d,env=env,input=stim,
                    capture_output=True,timeout=1500)
    raw=p.stdout
    need(p.returncode==0 and raw.endswith(b"DRAINED") and len(raw)==len(keys)*stride+7,
         "incomplete simulation "+str((p.returncode,p.stderr[-160:])))
    rows=[]
    for i,k in enumerate(keys):
        headroom()
        pos=stride*i
        magic,j,cycles,stall,fg,flags,num,area,crc,hits=struct.unpack_from("<10I",raw,pos)
        need((magic,j)==(0x56314351,i) and cycles<895000 and not (stall or flags),"RTL counters")
        body=raw[pos+40:pos+stride]
        z=np.frombuffer(body,"u1").reshape(H,W,5)
        q=z[:,:,0].astype("u2")+(z[:,:,1].astype("u2")<<8)
        c=z[:,:,2].copy()
        measured=dict(fg=fg,components=num,largest=area,crc=crc,hits=hits)
        need(measured==compute(q),"incorrect component statistics")
        l,r=scene(k,261,coeff)
        vl=np.ones_like(l)
        vl[-1,:]=vl[:,-1]=0
        l[vl==0]=0
        b,vr=reg.chart_inverse(r,coeff)
        need(np.array_equal(l,z[:,:,3]) and np.array_equal(b,z[:,:,4]),"remap")
        u,v=camera(l,b,rule,vl,vr.astype("u1"))
        mismatch=(u!=q)|(v!=c)
        y,x=np.nonzero(mismatch)
        delta=dict(q=int((q!=u).sum()),c=int((c!=v).sum()),any=int(len(x)))
        if len(x):
            delta.update(example=[[int(a) for a in (i,j,q[i,j],u[i,j],c[i,j],v[i,j])]
                          for i,j in zip(y[:4],x[:4])],
                   interior=int(mismatch[12:-12,108:-12].sum()),
                   range=[int(x.min()),int(y.min()),int(x.max()),int(y.max())])
        rows.append(dict(chart=k,hash=digest(body),cycles=cycles,regions=measured,mismatch=delta,
                         quality=chart(k,l,b,q,c)))
        print(k,cycles,num,delta,round(time.perf_counter()-start,2),flush=True)
    need(rows[0]["hash"]==rows[-1]["hash"] and provenance==pins() and verify(n)[2]==cfg,"state leak or change")
    proof=dict(engine=n,manifest=sha(d/"manifest.json"),source=provenance,executable=sha(exe),charts=rows,
           mode=mode,method=rule,synthetic=True,physical=False,stimulus=digest(stim),expected=H*W*len(keys),
           matching=not any(r["mismatch"]["any"] for r in rows))
    path=OUT/("aperture_full_"+stamp()+".json")
    print("COMMIT",path.stem,store(path,proof),flush=True)
    if not proof["matching"]:raise SystemExit(2)
if __name__=="__main__":run(*sys.argv[1:])

