"""Perspective seed tests on unmodified training pairs. Single-frame, no reference."""
from paired_v9 import observations,np,json,ROOT,OUT,sha,save,score,GROUPS
from pathlib import Path
import argparse,cv2,time,psutil,shutil
from metrology_v6 import canonicalize_pair
from observed_cuboid_v9 import camera_rays
from observed_support_v9 import estimate,local_valid
from metrology_v9 import support_after_update
from plane_model_v7 import mad
from perspective_seed_v9 import fit_boundary,contrast
import facet_strip_v9 as facet
import outline_statistics_v9 as optics
from plane_alignment_v9 import adjust
from silhouette_v71 import project


def predict(packet,mode):
    left,right,disp,params=packet
    cam=tuple(params[k] for k in ("fx","fy","cx","cy","baseline_mm","d_cx"))
    conf=params.get("conf_u8")
    d,valid,_,weights=canonicalize_pair(disp,6,cam[5],conf,True)
    if conf is not None:valid&=(conf&16)==0
    fb=cam[0]*cam[4]
    valid&=(d>fb/12000)&(d<fb/120)
    rays=camera_rays(d.shape,*cam[:4])
    plane=estimate(rays,d,valid,weights,fb)
    n,b=plane["n"],plane["d"]
    valid=local_valid(plane,d,valid)
    e=np.cross(n,[1.,0.,0.])
    e/=np.linalg.norm(e)
    basis=np.column_stack((e,np.cross(n,e)))
    noise=max(1./(np.sqrt(12)*64),mad((d-plane["desk"])[plane["mask"]]))
    region,levels=contrast(left,plane,d,valid,noise)
    q,initial=fit_boundary(region,n,b,basis,cam)
    h=None
    pri=None
    if mode.endswith("top"):
        try:
            H,s,detail=adjust((left,right),q,plane,basis,cam,noise,d,valid)
            if s<.05*q[5]:pri=(H,max(s,.025))
            h=detail
        except ValueError as ex:h=dict(reject=str(ex))
    if mode.startswith("facet"):
        out,info=facet.fit((left,right),q,n,b,basis,cam,None,pri)
    else:
        out,info=optics.refine((left,right),q,n,b,basis,cam,None,pri)
    check=support_after_update(out,n,b,basis,cam,disp,6,conf,noise)
    L,W=sorted(out[3:5],reverse=True)
    z=check["depth_mm"]
    req=1. if z<750 else 1.5 if z<1500 else 2. if z<2500 else 3.
    veto=[]
    if min(info["gains"])<=0:veto.append("no_binocular_gain")
    if not .46<info["sigma"]<1.6:veto.append("blur")
    if max(info["sigma_pct"])>req:veto.append("uncertainty")
    if check["coverage"]<.5 or check["support"]<=.6:veto.append("raw_depth")
    if check["top_points"]<20:veto.append("roof")
    if W*cam[0]/z<5:veto.append("resolution")
    if initial["p90"]>2.:veto.append("edge")
    return dict(valid=True,pred=[L,W,out[5]],pose=dict(center_table_mm=out[:2].tolist(),
        yaw_rad=float(out[2]),dims_xy_mm=out[3:5].tolist(),plane_d=b,desk_noise_px=noise),
        normal=n.tolist(),initial_q=q.tolist(),fit=info,contour=initial,levels=levels,alignment=h,raw=check,
        veto=veto,release=not veto)


def run(name,group,mode):
    assert name.isalnum()
    folder=OUT/f"projection_{name}_{group}"
    folder.mkdir()
    files=[Path(__file__),Path(__file__).with_name("paired_v9.py"),*sorted((ROOT/"software/host_pc").glob("*v9.py"))]
    src={p.relative_to(ROOT).as_posix():sha(p) for p in files}
    save(folder/"sources.json",dict(sources=src,mode=mode,group=group))
    for p in files:shutil.copyfile(p,folder/p.name)
    counts=np.zeros(5,dtype=int)
    t0=time.monotonic()
    with (folder/"scenes.jsonl").open("x",encoding="utf8") as data:
        for packet,ideal,meta in observations(group):
            while psutil.virtual_memory().available<1200*1024**2:time.sleep(4)
            t=time.monotonic()
            try:out=predict(packet,mode)
            except (ValueError,np.linalg.LinAlgError,cv2.error) as error:
                out=dict(valid=False,release=False,reason=str(error))
            out.update(ms=(time.monotonic()-t)*1000,method="projection")
            row=score(out,meta)
            counts+=[1,int(row["valid"]),int(row["passed"]),int(row["release"]),
                     int(row["release"] and not row["passed"])]
            print(json.dumps(row,allow_nan=False,default=lambda v:v.tolist()),file=data,flush=True)
            if counts[0]%8==0:print(group,mode,counts,round(time.monotonic()-t0,1),flush=True)
    assert all(sha(ROOT/k)==v for k,v in src.items())
    save(folder/"complete.json",dict(counts=counts.tolist(),records=sha(folder/"scenes.jsonl"),sources=sha(folder/"sources.json")))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("name")
    p.add_argument("groups",nargs="+",choices=GROUPS)
    p.add_argument("--mode",choices=("facet","strip","facettop","striptop"),default="facet")
    a=p.parse_args()
    psutil.Process().nice(psutil.BELOW_NORMAL_PRIORITY_CLASS)
    for g in a.groups:run(a.name,g,a.mode)
