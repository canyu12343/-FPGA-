"""Training-only paired refinement with fixed M proposals. No holdout or real data."""
from paired_v9 import observations,np,json,ROOT,OUT,sha,save,score,GROUPS
import visible_faces_v9 as geo
from metrology_v9 import support_after_update
import argparse,cv2,time,psutil,shutil
from pathlib import Path


def solve(packet,seed,use_proposal=False):
    l,r,d,params=packet
    cam=tuple(params.get(k,0.) for k in ("fx","fy","cx","cy","baseline_mm","d_cx"))
    pose=seed["pose"]
    g=seed["geometry"]
    n=np.asarray(seed["normal"])
    b=pose["plane_d"]
    e=np.cross(n,[1.,0.,0.])
    e/=np.linalg.norm(e)
    basis=np.column_stack((e,np.cross(n,e)))
    q=np.r_[pose["center_table_mm"],pose["yaw_rad"],pose["dims_xy_mm"],seed["pred"][2]]
    if use_proposal:q=np.asarray(g.get("proposal_q",q))
    soft=None
    aux=g.get("alignment",{})
    if aux.get("sigma_mm",np.inf)<.05*q[5]:
        soft=(aux["height"],max(.025,aux["sigma_mm"]))
    conf=params.get("conf_u8")
    noise=pose["desk_noise_px"]
    result,info=geo.fit((l,r),q,n,b,basis,cam,d,6,conf,noise,soft)
    check=support_after_update(result,n,b,basis,cam,d,6,conf,noise)
    L,W=sorted(result[3:5],reverse=True)
    z=check["depth_mm"]
    req=1. if z<750 else 1.5 if z<1500 else 2. if z<2500 else 3.
    veto=[]
    if min(info["gains"][:2])<=0:veto.append("no_binocular_gain")
    if not .46<info["sigma"]<1.6:veto.append("blur")
    if max(info["sigma_pct"])>req:veto.append("uncertainty")
    if check["coverage"]<.5 or check["support"]<=.6:veto.append("raw_depth")
    if check["top_points"]<20:veto.append("roof")
    if W*cam[0]/z<5:veto.append("resolution")
    return dict(valid=True,pred=[L,W,result[5]],pose=dict(center_table_mm=result[:2].tolist(),
        yaw_rad=float(result[2]),dims_xy_mm=result[3:5].tolist(),plane_d=b,desk_noise_px=noise),
        normal=n.tolist(),fit=info,raw=check,veto=veto,release=not veto)


def inputs(group,base):
    p=OUT/f"paired_m01_{group}"
    seal=json.loads((p/"complete.json").read_text())
    assert sha(p/"scenes.jsonl")==seal["records"] and sha(p/"sources.json")==seal["sources"]
    data=[r for r in map(json.loads,(p/"scenes.jsonl").read_text().splitlines()) if r["method"]==base]
    assert len(data)==(80 if group in ("carton","white") else 40)
    for old,(packet,ideal,meta) in zip(data,observations(group)):
        assert (old["index"],old["source"])==(meta["index"],meta["source"])
        if base=="ideal":
            l,r,d,c=packet
            assert ideal is not None
            packet=(l,r,ideal,{k:v for k,v in c.items() if k!="conf_u8"})
        seed={k:old[k] for k in ("pose","normal","pred","geometry") if k in old} if old["valid"] else None
        yield packet,seed,meta,old


def run(name,group,base,proposal):
    assert name.isalnum()
    directory=OUT/f"faces_{name}_{base}_{group}"
    directory.mkdir()
    def source():
        files=[Path(__file__),Path(geo.__file__),Path(__file__).with_name("paired_v9.py"),
               *sorted((ROOT/"software/host_pc").glob("*v9.py"))]
        return {f.relative_to(ROOT).as_posix():sha(f) for f in files}
    before=source()
    save(directory/"sources.json",dict(sources=before,group=group,base=base,proposal=proposal))
    for f in before:shutil.copyfile(ROOT/f,directory/Path(f).name)
    counts=np.zeros(7,dtype=int)
    start=time.monotonic()
    with (directory/"scenes.jsonl").open("x",encoding="utf8") as output:
        for packet,seed,meta,old in inputs(group,base):
            while psutil.virtual_memory().available<1050*1024**2:time.sleep(4)
            t=time.perf_counter()
            try:
                if not seed:raise ValueError("no_seed")
                result=solve(packet,seed,proposal)
            except (ValueError,np.linalg.LinAlgError,cv2.error) as error:
                result=dict(valid=False,release=False,reason=str(error))
            result.update(method="faces",ms=(time.perf_counter()-t)*1000)
            row=score(result,meta)
            if base=="ideal":row.pop("mae",None);row.pop("fraction",None)
            counts+=[1,int(old["passed"]),int(row["valid"]),int(row["passed"]),int(row["release"]),
                     int(row["release"] and not row["passed"]),int(old["passed"] and not row["passed"])]
            print(json.dumps(row,allow_nan=False,default=lambda o:o.tolist()),file=output,flush=True)
            if counts[0]%8==0:print(group,base,counts,round(time.monotonic()-start,1),flush=True)
    assert before==source()
    save(directory/"complete.json",dict(counts=counts.tolist(),records=sha(directory/"scenes.jsonl"),
                                       sources=sha(directory/"sources.json")))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("name")
    p.add_argument("groups",nargs="+",choices=GROUPS)
    p.add_argument("--base",choices=("m","ideal"),default="m")
    p.add_argument("--proposal",action="store_true")
    a=p.parse_args()
    psutil.Process().nice(psutil.BELOW_NORMAL_PRIORITY_CLASS)
    for g in a.groups:run(a.name,g,a.base,a.proposal)
