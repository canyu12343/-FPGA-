"""Development comparison. Reuses only V9 single-frame proposals, never labels as input.
For exploration, no publication policy here. All rejected trials remain in the table.
"""
import argparse,shutil,time,psutil
from dev_cache import np,ctl,OUT,CACHE,sha,save,Path,json,get
import outline_statistics_v9 as st


def trial(images,result,cam,soft=False,short_lock=False):
    if not result['valid']:raise ValueError("original_failure")
    z=result['pose']
    fit=result["fit"]
    n=np.array(z["plane_n"])
    b=z['plane_d']
    ex=np.cross(n,[1.,0.,0.])
    ex/=np.linalg.norm(ex)
    basis=np.column_stack((ex,np.cross(n,ex)))
    g=tuple(cam[k] for k in ('fx','fy','cx','cy','baseline_mm','d_cx'))
    q=np.r_[z["center_table_mm"],z['yaw_rad'],z['dims_xy_mm'],result["pred"][2]]
    align=fit.get("alignment",{})
    sd=align['sigma_mm'] if align.get("used") else None
    params=[st.project(q,n,b,basis,g,e) for e in (0,1)]
    visibility=np.minimum(*[st.separations(uv) for uv in params])
    # One optical FWHM is the same condition as in the independent
    # reference branch. Preserve the existing point estimate when height
    # lacks optical leverage. No confidence credit is earned by this lock.
    ambiguous=bool(short_lock and sd is None and visibility[2]<2.355*.85)
    if ambiguous:sd=1.e6
    terms=None
    if soft and sd is None and align.get("sigma_mm",np.inf)<.05*q[5]:
        terms=(align["height"],max(.025,align["sigma_mm"]))
    proposed,info=st.refine(images,q,n,b,basis,g,sd,terms)
    info["ambiguous"]=ambiguous
    pred=np.r_[sorted(proposed[3:5],reverse=True),proposed[5]]
    return pred,info


def run(name,group,soft=False,pre=False,short_lock=False):
    loc=OUT/(("fit_lpre_single_" if pre else "fit_lsingle_")+group)
    record=loc/"scenes.jsonl"
    results=list(map(json.loads,record.read_text().splitlines()))
    src=loc/"manifest.json"
    stimuli=CACHE/group/"cases.json"
    inputs=json.loads(stimuli.read_text())
    prev=json.loads(src.read_text())
    if sha(stimuli)!=prev["stimuli"] or len(results)!=40:raise ValueError("source")
    active=[Path(st.__file__),Path(__file__),Path(__file__).with_name('dev_cache.py'),
            ctl.ROOT/"software/host_pc/contour_psf_v9.py",ctl.ROOT/"software/host_pc/silhouette_v71.py",record,src,stimuli]
    if pre:
        if group!="photo":raise ValueError("not available")
        batch=CACHE.parent/"bursts_train/batch01"
        mf=batch/"manifest.json"
        assert prev["batch"]==sha(mf)
        seq=json.loads(mf.read_text())
        active.append(mf)
    signature=lambda:{p.relative_to(ctl.ROOT).as_posix():sha(p) for p in active}
    hashes=signature()
    assert name.isalnum()
    dest=OUT/("strip_"+name+"_"+group)
    dest.mkdir()
    save(dest/"trial.json",dict(sources=hashes,soft=soft,group=group,pre=pre,short_lock=short_lock))
    for p in active[:2]:shutil.copyfile(p,dest/p.name)
    ns=0
    begin=time.monotonic()
    with (dest/"results.jsonl").open("x",encoding="utf8") as f:
        for i,(item,solver) in enumerate(zip(inputs["rows"],results)):
            while psutil.virtual_memory().available<1250*1024**2:
                if time.monotonic()-begin>1800:raise RuntimeError("memory pressure")
                time.sleep(5)
            assert item["info"]["scene"]==solver["scene"] and i==solver["index"]
            left,right,q,cam=get(group,item)
            if pre:
                path=batch/f"burst_{i:03d}.npz"
                assert sha(path)==seq["rows"][i]["sha256"]
                with np.load(path,allow_pickle=False) as z:left,right=z['left'],z['right']
            obs={k:solver[k] for k in ("valid","fit","pose","pred")}
            start=time.perf_counter()
            try:
                pred,info=trial((left,right),obs,cam,soft,short_lock)
            except (ValueError,np.linalg.LinAlgError) as exc:
                pred=np.array(solver["pred"])
                info=dict(failed=str(exc))
            t=1000*(time.perf_counter()-start)
            ratio=pred/solver["truth"]
            err=100*(np.r_[ratio,ratio.prod()]-1)
            passed=bool(max(abs(err))<{500:1.,1000:1.5,2000:2.,3000:3.}[solver["z"]])
            ns+=passed
            row=dict(index=i,pred=pred.tolist(),err=err.tolist(),fit=info,passed=passed,ms=t)
            print(json.dumps(row,allow_nan=False),file=f,flush=True)
            if i%10==9:print(group,i+1,ns,round(time.monotonic()-begin,1),flush=True)
    if signature()!=hashes:raise RuntimeError("inputs changed")
    save(dest/"done.json",dict(n=len(results),success=ns,sha=sha(dest/"results.jsonl")))


if __name__=="__main__":
    ap=argparse.ArgumentParser()
    ap.add_argument("name")
    ap.add_argument("groups",nargs="+",choices=("texture","photo","near_vga"))
    ap.add_argument("--soft",action="store_true")
    ap.add_argument("--short-lock",action="store_true")
    ap.add_argument("--pre",action="store_true")
    args=ap.parse_args()
    psutil.Process().nice(psutil.BELOW_NORMAL_PRIORITY_CLASS)
    for g in args.groups:run(args.name,g,args.soft,args.pre,args.short_lock)
