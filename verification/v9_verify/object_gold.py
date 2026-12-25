"""TRAIN-only OSC9, same rectified pixels and validity mask into the independent Python cost/SGM/ZNCC implementation."""
import os
for key in ("OMP_NUM_THREADS","OPENBLAS_NUM_THREADS","MKL_NUM_THREADS","NUMBA_NUM_THREADS"):os.environ[key]="1"
from object_wire import Path,SIM,OUT,ROOT,sha,inputs,decode,VIEWS,record,check,np,json,protocol,datetime,save
import sys,re,hashlib,argparse,gc,time,psutil
sys.path.insert(0,str(ROOT/"verification/sim_python"))
import stereo_v6_golden as reference
HERE=Path(__file__).resolve()


def hashes():
    files=[HERE,HERE.with_name("object_wire.py"),*(ROOT/"verification/sim_python"/(f+".py") for f in ("stereo_v5_golden","stereo_v6_golden"))]
    return {p.relative_to(ROOT).as_posix():sha(p) for p in files}


def frame_hash(r):
    a=hashlib.sha256()
    for k in ("left","right","disp_q","conf"):a.update(r[k].tobytes())
    return a.hexdigest()


def golden(f):
    if not reference.HAS_NUMBA:raise ValueError("need reference kernels")
    ok=np.ones((480,640),"u1")
    ok[-1,:]=0
    ok[:,-1]=0
    # Identity bilinear remap consumes the complete 2x2 footprint even at integer coordinates.
    res=reference.run_stereo_v6(f["left"],f["right"],dmax=96,frac=6,ok_l=ok,ok_r=ok,
                                strict_mask=True,strict_c63=True,use_zncc=True)
    return res["ref_q"].copy(),res["ref_conf"].copy()


def compare(f,q,c):
    rtl,rc=f["disp_q"],f["conf"]
    check(q.dtype==rtl.dtype and c.dtype==rc.dtype and q.shape==c.shape==rtl.shape,"wrong raster")
    mismatch=q!=rtl
    flag=c!=rc
    both=protocol.reliable(q,c)&protocol.reliable(rtl,rc)
    trusted=protocol.reliable(q,c)^protocol.reliable(rtl,rc)
    delta=np.abs(rtl.astype(int)-q.astype(int))
    y,x=np.nonzero(mismatch|flag)
    first=[[int(i),int(j),int(q[j,i]),int(rtl[j,i]),int(c[j,i]),int(rc[j,i])] for j,i in zip(y[:4],x[:4])]
    return dict(samples=int(q.size),q_errors=int(mismatch.sum()),flag_errors=int(flag.sum()),trust_errors=int(trusted.sum()),
                joint=int(both.sum()),joint_q_errors=int(np.count_nonzero(mismatch&both)),
                joint_max_lsb=int(np.max(delta[both],initial=0)),wire_crc32=f["crc32"],frame_sha256=frame_hash(f),
                gold_sha256=hashlib.sha256(q.tobytes()+c.tobytes()).hexdigest(),first=first)


def run(receipt,folder,produce):
    check(re.fullmatch(r"object_gold_\d{8}_\d{6}_\d{6}",folder.name) and folder.resolve().parent==SIM,"isolated output")
    check(re.fullmatch(r"objects_\d{8}_\d{6}_\d{6}\.json",receipt.name) and receipt.parent.resolve()==OUT,
          "source receipt")
    r=json.loads(receipt.read_bytes())
    path=SIM/r["run"]
    check(receipt.stem==path.name and record(path)==r,"wire receipt")
    raw=inputs()
    start=hashes()
    rows=[]
    for group,ids in VIEWS.items():
        frames=decode(path/group,raw,group)
        for i,f in zip(ids,frames,strict=True):
            p=folder/(group+"_"+str(i)+".npz")
            if produce:
                gc.collect()
                before=time.monotonic()
                while psutil.virtual_memory().available<1500*1024**2:
                    if time.monotonic()-before>3000:raise RuntimeError("insufficient memory for one VGA comparison")
                    time.sleep(5)
                q,c=golden(f)
                with p.open("xb") as stream:np.savez(stream,q=q,c=c)
            else:
                with np.load(p,allow_pickle=False) as z:q,c=z["q"],z["c"]
            row=dict(group=group,index=i,profile_id=f["calib_id"],artifact=sha(p),**compare(f,q,c))
            rows.append(row)
            print(datetime.now(),group,i,row["q_errors"],row["flag_errors"],row["trust_errors"],row["first"][:1],flush=True)
    check(start==hashes() and len(rows)==12,"input changes")
    totals={k:sum(r[k] for r in rows) for k in ("samples","q_errors","flag_errors","trust_errors","joint","joint_q_errors")}
    return dict(train_only=True,physical=False,run=folder.name,wire=path.name,receipt=sha(receipt),sources=start,
                rows=rows,totals=totals,bit_exact=not (totals["q_errors"] or totals["flag_errors"]))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    modes=p.add_mutually_exclusive_group(required=True)
    modes.add_argument("--wire",type=Path)
    modes.add_argument("--check",type=Path)
    a=p.parse_args()
    if a.check:
        target=a.check
        data=json.loads(target.read_bytes())
        check(run(OUT/(data["wire"]+".json"),SIM/data["run"],False)==data,"changed paired evidence")
    else:
        d=SIM/("object_gold_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
        d.mkdir()
        target=OUT/(d.name+".json")
        print(d,flush=True)
        data=run(a.wire,d,True)
        save(target,data)
    print("PASS reference storage audit",target,sha(target))
    print("Bit exact",data["bit_exact"],data["totals"])
    if not data["bit_exact"]:raise SystemExit(2)

