"""Existing local slot A only. Measure simultaneous coverage and repeatability.

Anonymous pipes, no temporary pixel files. Never export features, pixels,
or individual coordinates. This is a negative, low-light diagnostic with
no dimensions. No parameters are estimated here.
"""
from component_sim_v10 import (verify,compute,H,W,np,cv2,sys,os,subprocess,struct,
                               sha,Path,stamp,need,json,store,check)
from vertical_probe_v10 import reliable,signed_support
from geometry_v10 import vertical_fit as reg
from desk_session import frames,CAMA,BOX,ROOT

def gate(q,c):
    trusted=reliable(q,c)
    mask=signed_support(q,c)
    return dict(credible=int(trusted.sum()),refined=int((trusted & (c>=128)).sum()),
                supported=int(mask.sum()),high_code=int((trusted & (q>=4480)).sum()))

def compare(a,b):
    q,c=a
    u,d=b
    shared=reliable(q,c)&reliable(u,d)
    dist=np.abs(q.astype("i4")-u)
    return dict(shared=int(shared.sum()),within1=int(np.count_nonzero(shared & (dist<=64))),
        within3=int(np.count_nonzero(shared & (dist<=192))),
        supported_both=int(np.count_nonzero(signed_support(q,c)&signed_support(u,d))))

def run(name,proof):
    ref=ROOT/"board_test_kit/results_v10"/proof
    need(ref.resolve().parent==ROOT/"board_test_kit/results_v10" and ref.name.startswith("component_engine_"),
         "component proof required")
    cfg=check(json.loads(ref.read_bytes()),name)
    d,p,cfg2=verify(name)
    need(cfg==cfg2,"model")
    coeff=cfg["grid"]["coefficients"]
    old=list(frames("a"))
    need(len(old)==8,"A only")
    inp=b"".join(np.stack((v["raw_left"],v["raw_right"]),axis=2).tobytes() for v in old)
    env=dict(os.environ,PATH="D:/computer/mingw64/bin;"+os.environ["PATH"])
    process=subprocess.run([p,"8","0"],input=inp,stdout=subprocess.PIPE,stderr=subprocess.PIPE,
                           cwd=d,env=env,timeout=1800)
    stride=40+W*H*5
    raw=process.stdout
    need(process.returncode==0 and len(raw)==stride*8+7 and raw.endswith(b"DRAINED"),"simulation failure")
    changes=[]
    before=after=prev_l=None
    for i,f in enumerate(old):
        pos=stride*i
        magic,index,t,stalls,fg,flags,count,largest,crc,hits=struct.unpack_from("<10I",raw,pos)
        need((magic,index)==(0x56314351,i) and t<895000 and not stalls and not flags,"contract")
        z=np.frombuffer(raw,dtype="u1",count=5*W*H,offset=pos+40).reshape(H,W,5)
        q=z[:,:,0].astype("u2")+(z[:,:,1].astype("u2")<<8)
        c=z[:,:,2].copy()
        need(compute(q)==dict(fg=fg,components=count,largest=largest,crc=crc,hits=hits),"topology")
        ref_r,_=reg.chart_inverse(f["raw_right"],coeff)
        need(np.array_equal(f["left"],z[:,:,3]) and np.array_equal(ref_r,z[:,:,4]),"pixel discrepancy")
        a,b=(f["disp_q"].copy(),f["conf"].copy()),(q,c)
        r=dict(original=gate(*a),row=gate(*b),equal=int(np.count_nonzero(a[0]==b[0])),
               components=count,pipeline=t)
        if i:
            r.update(adjacent_original=compare(before,a),adjacent_row=compare(after,b),
                     raw_delta=float(np.mean(cv2.absdiff(f["raw_left"],prev_l))))
        changes.append(r)
        before,after,prev_l=a,b,f["raw_left"]
    need(verify(name)[2]==cfg,"changed image")
    report=dict(hardware_input=True,hardware_output=False,local_only=True,metric=False,truth=False,
         inputs=sha(CAMA/"a/manifest.json"),driver=sha(Path(__file__)),proof=sha(ref),
         image=cfg["parent"],paired=changes)
    out=BOX/("desk_row_"+stamp()+".json")
    store(out,report)
    for k in ("original","row"):
        totals={label:sum(x[k][label] for x in changes) for label in changes[0][k]}
        adj={label:sum(x["adjacent_"+k][label] for x in changes[1:]) for label in changes[1]["adjacent_"+k]}
        print(k,{label:round(100*n/(8*W*H),4) for label,n in totals.items()},
              "adjacent",adj,flush=True)
    print("VERIFIED",out.name,sha(out))

if __name__=="__main__":run(*sys.argv[1:])
