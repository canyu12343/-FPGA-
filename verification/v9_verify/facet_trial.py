"""Fit a facet-specific strip likelihood to cached TRAIN proposals."""
from face_optics_trial import inputs,ROOT,OUT,Path,save,sha,GROUPS,score
import numpy as np,json,argparse,time,psutil,shutil,cv2
from metrology_v9 import support_after_update
import facet_strip_v9 as facet
import outline_statistics_v9 as optics
from silhouette_v71 import project


def solve(packet,seed,mode):
    l,r,d,params=packet
    cam=tuple(params.get(k,0.) for k in ("fx","fy","cx","cy","baseline_mm","d_cx"))
    pose=seed["pose"]
    g=seed["geometry"]
    n=np.asarray(seed["normal"])
    b=pose["plane_d"]
    e=np.cross(n,[1.,0.,0.])
    e/=np.linalg.norm(e)
    basis=np.column_stack((e,np.cross(n,e)))
    orig=np.r_[pose["center_table_mm"],pose["yaw_rad"],pose["dims_xy_mm"],seed["pred"][2]]
    q=np.asarray(g.get("proposal_q",orig))
    height=g.get("alignment",{})
    precise=height.get("sigma_mm") if height.get("used") else None
    edges=[optics.separations(project(q,n,b,basis,cam,e)) for e in (0,1)]
    ambiguous=bool(precise is None and np.minimum(*edges)[2]<2.355*.85)
    term=None
    if not ambiguous and precise is None and height.get("sigma_mm",np.inf)<.05*q[5]:
        term=(height["height"],max(.025,height["sigma_mm"]))
    result,info=facet.fit((l,r),q,n,b,basis,cam,precise,term,ambiguous,mode=mode)
    check=support_after_update(result,n,b,basis,cam,d,6,params.get("conf_u8"),pose["desk_noise_px"])
    L,W=sorted(result[3:5],reverse=True)
    z=check["depth_mm"]
    req=1. if z<750 else 1.5 if z<1500 else 2. if z<2500 else 3.
    veto=[v for v in g.get("veto",[]) if v in ("geometry","roof_support","underresolved_width","thin_side_without_roof")]
    if ambiguous:veto.append("unresolved_height")
    if min(info["gains"])<=0:veto.append("no_binocular_gain")
    if not .46<info["sigma"]<1.6:veto.append("blur")
    if max(info["sigma_pct"])>req:veto.append("uncertainty")
    if check["coverage"]<.5 or check["support"]<=.6:veto.append("raw_depth")
    if check["top_points"]<20:veto.append("roof")
    if W*cam[0]/z<5:veto.append("resolution")
    return dict(valid=True,pred=[L,W,result[5]],pose=dict(center_table_mm=result[:2].tolist(),
        yaw_rad=float(result[2]),dims_xy_mm=result[3:5].tolist(),plane_d=b,desk_noise_px=pose["desk_noise_px"]),
        normal=n.tolist(),fit=info,raw=check,veto=veto,release=not veto)


def run(name,group,mode):
    assert name.isalnum()
    folder=OUT/f"facet_{name}_{group}"
    folder.mkdir()
    files=[Path(__file__),Path(__file__).with_name("face_optics_trial.py"),*sorted((ROOT/"software/host_pc").glob("*v9.py"))]
    src={p.relative_to(ROOT).as_posix():sha(p) for p in files}
    save(folder/"sources.json",dict(sources=src,mode=mode,group=group))
    for p in files:shutil.copyfile(p,folder/p.name)
    counts=np.zeros(7,dtype=int)
    t0=time.monotonic()
    with (folder/"scenes.jsonl").open("x",encoding="utf8") as data:
        for packet,seed,meta,old in inputs(group,"m"):
            while psutil.virtual_memory().available<1150*1024**2:time.sleep(4)
            t=time.monotonic()
            try:
                if not seed:raise ValueError("no_seed")
                out=solve(packet,seed,mode)
            except (ValueError,np.linalg.LinAlgError,cv2.error) as error:
                out=dict(valid=False,release=False,reason=str(error))
            out.update(ms=(time.monotonic()-t)*1000,method="facet")
            row=score(out,meta)
            counts+=[1,int(old["passed"]),int(row["valid"]),int(row["passed"]),int(row["release"]),
                     int(row["release"] and not row["passed"]),int(old["passed"] and not row["passed"])]
            print(json.dumps(row,allow_nan=False,default=lambda v:v.tolist()),file=data,flush=True)
            if counts[0]%8==0:print(group,mode,counts,round(time.monotonic()-t0,1),flush=True)
    assert all(sha(ROOT/k)==v for k,v in src.items())
    save(folder/"complete.json",dict(counts=counts.tolist(),records=sha(folder/"scenes.jsonl"),sources=sha(folder/"sources.json")))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("name")
    p.add_argument("groups",nargs="+",choices=GROUPS)
    p.add_argument("--mode",choices=("mean","both","cov"),default="both")
    a=p.parse_args()
    psutil.Process().nice(psutil.BELOW_NORMAL_PRIORITY_CLASS)
    for g in a.groups:run(a.name,g,a.mode)
