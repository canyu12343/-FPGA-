"""Offline TRAIN transfer. No socket, no dummy calibration, no live model export.

Decode Verilated frames under the real identity profile. Keep metric access
disabled there. Compare estimator inputs in the lab, using each simulator
camera's nominal parameters in a separate function. Scene truth enters only
the scorer. Do not treat these data as camera accuracy.
"""
import os
for var in ("OPENBLAS_NUM_THREADS","MKL_NUM_THREADS","OMP_NUM_THREADS","NUMEXPR_NUM_THREADS"):
    os.environ[var]="1"
from object_wire import ROOT,SIM,OUT,sha,save,np,json,inputs,decode,record,VIEWS,Path,check,protocol,datetime
from quality_bank import PACK,raster
from compare_runtime_fit import score
from contest_thin_surface_v9 import locate
from contest_geometry_v9 import at_pixel
from contest_measure_v9 import solve
from contest_decision_v9 import verify,POLICY
from contest_record_v9 import dump
from object_gold import frame_hash
from object_wire import hashes as source
import argparse,cv2,itertools,math
HERE=Path(__file__).resolve()


def hashes():
    files=[HERE,HERE.with_name("object_gold.py")]
    files+=[ROOT/"software/host_pc"/(k+".py") for k in ("contest_measure_v9","contest_decision_v9","contest_precision_v9",
            "support_refit_v9","desk_registration_v9","edge_bundle_v9","contest_record_v9","contest_thin_surface_v9",
            "contest_locator_v9")]
    return {**source(),**{p.relative_to(ROOT).as_posix():sha(p) for p in files}}


def oracle(item):
    t=item["info"]
    c=item["cam"]
    z=t["z"]
    center=np.array([0.,0.,z])
    if item["group"] in ("carton","white"):
        meta=json.loads((PACK/"design.json").read_bytes())["training"][item["index"]]
        center[:2]=[meta["du"]*z/c["fx"],meta["dv"]*z/c["fy"]]
    t0,phi=np.radians([t["pitch"],t["yaw"]])
    normal=np.array([0.,-np.cos(t0),-np.sin(t0)])
    a=np.r_[1.,0.,0.];b=np.cross(normal,a)
    axes=np.column_stack((a*np.cos(phi)+b*np.sin(phi),b*np.cos(phi)-a*np.sin(phi),normal))
    extent=np.asarray(t["truth"])/2.
    vertices=center+(np.array(list(itertools.product((-1.,1.),repeat=3)))*extent)@axes.T
    focal=np.r_[c["fx"],c["fy"]]
    cp=np.r_[c["cx"],c["cy"]]
    projected=vertices[:,:2]*focal/vertices[:,2:]+cp
    lo=np.maximum(0,np.floor(projected.min(0)).astype(int))
    hi=np.minimum([639,479],np.ceil(projected.max(0)).astype(int))
    y,x=np.mgrid[lo[1]:hi[1]+1,lo[0]:hi[0]+1]
    pixels=np.column_stack((x.ravel(),y.ravel()))
    rays=np.column_stack(((pixels-cp)/focal,np.ones(x.size)))
    u=rays@axes
    u=np.where(abs(u)<1.e-12,1.e-12,u)
    tmin=(center@axes-extent)/u
    tmax=(center@axes+extent)/u
    near=np.minimum(tmin,tmax).max(1)
    far=np.maximum(tmin,tmax).min(1)
    keep=(near>0)&(near<=far)
    p=pixels[keep]
    xyz=rays[keep]*near[keep,None]
    return p,c["fx"]*c["baseline_mm"]/near[keep]+c["d_cx"],xyz.mean(0),np.r_[lo,hi],center


def predict(left,right,q,c,cam):
    # This inference sees only the four measured images and camera geometry.
    detection=locate(q,c,cam,(left,right))
    detection.pop("ms",None)
    trusted=np.where(protocol.reliable(q,c),q,65535).astype("<u2")
    fit=solve(left,right,trusted,c,cam,"cached")
    if "quality" in fit:verify(fit["quality"],fit["dimensions_mm"],cam)
    return json.loads(dump(dict(position=detection,fit=fit)))


def evaluate(inputs,result,item):
    left,right,q,c=inputs
    p,actual,ref,box,center=oracle(item)
    x,y=p.T
    good=protocol.reliable(q,c)[y,x]
    error=abs(q[y,x].astype(float)/64.-actual)
    delta=error[good]
    position=result["position"]
    fit=result["fit"]
    out=dict(trusted_pixels=int(good.sum()),visible_pixels=len(p),object_mae_px=float(delta.mean()) if len(delta) else None,
             object_p95_px=float(np.percentile(delta,95)) if len(delta) else None,reported="dimensions_mm" in fit,
             found=bool(position["found"]),prediction=result)
    if not item["info"]["raised"]:return out
    if position["found"]:
        a=np.asarray(position["box"])
        area=lambda b:np.prod(np.maximum(0,b[2:]-b[:2]+1))
        common=area(np.r_[np.maximum(a[:2],box[:2]),np.minimum(a[2:],box[2:])])
        overlap=float(common/(area(a)+area(box)-common))
        out.update(iou=overlap,surface_error_mm=float(np.linalg.norm(ref-position["xyz_mm"])))
    out["roi_good"]=out.get("iou",0)>=.50
    if out["reported"]:
        verify(fit["quality"],fit["dimensions_mm"],item["cam"])
        out["score"]=score(dict(solved=True,dims=fit["dimensions_mm"]),item["info"])
        out["center_error_mm"]=float(np.linalg.norm(center-fit["xyz_mm"]))
    return out


def summary(rows):
    out={}
    for name in ("cached","wire"):
        pos=[t[name] for t in rows if t["raised"]]
        neg=[t[name] for t in rows if not t["raised"]]
        vals=[t["object_mae_px"] for t in pos if t["object_mae_px"] is not None]
        accepted=[t for t in pos if t["reported"]]
        out[name]=dict(positive=len(pos),negative=len(neg),found=sum(t["found"] for t in pos),
                localized=sum(t["roi_good"] for t in pos),reported=len(accepted),
                within=sum(t["score"]["passed"] for t in accepted),flat_found=sum(t["found"] for t in neg),
                flat_dimensions=sum(t["reported"] for t in neg),median_object_mae_px=float(np.median(vals)))
    return out


def compare(receipt,previous=None):
    check(receipt.parent.resolve()==OUT and receipt.name.startswith("objects_"),"unknown capture")
    inputs0=json.loads(receipt.read_bytes())
    d=SIM/inputs0["run"]
    check(record(d)==inputs0,"source changed")
    source_hashes=hashes()
    roster=inputs()
    rows=[]
    for g,idx in VIEWS.items():
        for i,f in zip(idx,decode(d/g,roster,g),strict=True):
            item=roster[g,i]
            y,x=np.nonzero(protocol.reliable(f["disp_q"],f["conf"]))
            check(len(y)>0 and not f["calib_id"],"profile mismatch")
            readout=at_pixel(f,int(x[0]),int(y[0]),None)
            check(readout["reason"]=="uncalibrated" and "z_mm" not in readout,"unprotected live depth")
            q=f["disp_q"];c=f["conf"]
            a=raster(item)
            b=f["left"],f["right"],q,c
            # Preserve Q6 on the wire for the pixel reliability check. Restore
            # raw codes from disk for the locator in both arms of this comparison.
            old=dict(near_vga=ROOT/".sim_out/v9/optical_train/near_vga",white=PACK,carton=PACK)
            if g in old:
                path=old[g]/item["file"]
            else:path=ROOT/".sim_out/v9/far_vga_train_20261220_172319_888415"/item["file"]
            check(sha(path)==item["sha256"],"wrong development raster")
            with np.load(path,allow_pickle=False) as z:a=a[0],a[1],z["q"],a[3]
            r=dict(group=g,index=i,raised=item["info"]["raised"],z=item["info"]["z"],source=item["sha256"],
                   rtl=frame_hash(f),wire_crc32=f["crc32"],live_readout=readout)
            for method,data in (("cached",a),("wire",b)):
                answer=(predict(*data,item["cam"]) if previous is None else previous[len(rows)][method]["prediction"])
                r[method]=evaluate(data,answer,item)
            rows.append(r)
            if previous is None:
                print(g,i,r["wire"]["found"],r["wire"]["reported"],r["wire"]["prediction"]["fit"].get("reason"),flush=True)
    check(source_hashes==hashes(),"changed source")
    return dict(train_only=True,field_verified=False,identity_profile=0,live_metric_enabled=False,
                offline_camera_only=True,policy=POLICY,wire=d.name,receipt=sha(receipt),sources=source_hashes,
                rows=rows,summary=summary(rows))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    modes=p.add_mutually_exclusive_group(required=True)
    modes.add_argument("--wire",type=Path)
    modes.add_argument("--check",type=Path)
    a=p.parse_args()
    cv2.setNumThreads(1)
    if a.check:
        target=a.check
        r=json.loads(target.read_bytes())
        if r!=compare(OUT/(r["wire"]+".json"),r["rows"]):raise ValueError("different transfer receipt")
    else:
        target=OUT/("object_transfer_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f")+".json")
        r=compare(a.wire)
        save(target,r)
    print("PASS transfer audit",target,sha(target),r["summary"])
