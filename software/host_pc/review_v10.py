"""Offline review of a completed, calibrated OSC9 VGA session. Never reads a device.

Example:
    python -B software/host_pc/review_v10.py SESSION --out NEW_DIRECTORY
    python -B software/host_pc/review_v10.py SESSION --verify PREVIOUS_DIRECTORY
"""
import argparse,base64,hashlib,json,os
from pathlib import Path
for opt in ("OPENBLAS_NUM_THREADS","MKL_NUM_THREADS","NUMBA_NUM_THREADS","OMP_NUM_THREADS"):
    if __name__=="__main__":os.environ[opt]="1"
from recorded_pairs_v10 import digest,checked,decode,require
from contest_record_v9 import dump
from sampled_mesh_v10 import reconstruct,encode,cv2,np
from mesh_quality_v10 import layers
from mesh_topology_v10 import build
from guarded_shape_v10 import review
from raw_surface_v9 import NMIN
from contest_geometry_v9 import camera_ok
from silhouette_seed_v10 import check_planes

HERE=Path(__file__).resolve().parent
TEMPLATE=HERE/"review_v10.html"
VERSION="OSC9-offline-review-10.5"
FIELDS=np.dtype([("weight","<f8"),("level","u1")])
def sources():
    # Include the entire host geometry stack in a replay so changes in a
    # transitive camera or verification routine are visible in the receipt.
    files=sorted(HERE.glob("*.py"))+[TEMPLATE]
    return {f.name:digest(f) for f in files}

def raw_hash(samples):
    return hashlib.sha256(b"".join(a.tobytes(order="C") for a in samples)).hexdigest()

def picture(img):
    ok,png=cv2.imencode(".png",img)
    require(ok,"cannot_encode_sensor")
    return base64.b64encode(png).decode("ascii")

def safe_json(obj):
    # Data goes in a JSON script element. Do not let metadata escape it.
    return dump(obj).replace("&","\\u0026").replace("<","\\u003c").replace(">","\\u003e")

def selected_model(position,extra):
    if position["source"] not in ("observed","outline"):return None
    record=extra["options"][position["source"]]
    seed=record["seed"]
    return dict(table=seed["table"],sigma=seed["sigma"],pose=record["poses"][position["selected"]])

def inspect(samples,cam,context):
    camera_ok(cam)
    l,r,q,c=samples
    check_planes((l,r),q,c)
    require(q.shape==(480,640),"unqualified_geometry")
    identity=raw_hash(samples)
    position,shape,extra=review(*samples,cam)
    require(shape["field_verified"] is False,"invalid_claim")
    v,w,_=reconstruct(samples,cam,position,extra)
    model=selected_model(position,extra)
    masks=layers(v,position,extra)
    # The evidence mesh and the strict mesh are deliberately separate.
    # Fallback points do not have a confirmed common face, even when numerous.
    verified=w is not None
    use=masks["strict"] if verified else np.zeros(len(v),bool)
    if use.sum()<NMIN:use=np.zeros(len(v),bool)
    idx=np.flatnonzero(use)
    faces=build(v[use],q.shape,model,min_cos=2.**-.5)
    require((model is not None)==verified,"support_model_mismatch")
    weights=np.zeros(len(v),FIELDS)
    weights["weight"]=w if verified else 0.
    weights["level"]=use
    observed=encode(v,np.empty((0,3),"<i4")).replace(
        b"selected by fitted geometry",b"from the observed region only")
    files={"points.ply":observed,"support.bin":weights.tobytes()}
    if len(idx):files["surface.ply"]=encode(v[use],faces)
    details=dict(format=VERSION,context=context,camera=cam,inputs_sha=identity,
        field_verified=False,official_measurement=False,
        units="mm",basis="rectified left camera, +X right +Y down +Z forward",
        position=position,shape=shape,prior=extra["location"].get("xyz_mm"),support_model=model,
        topology=dict(local_cell_px=2,max_angle_deg=45,interpolated_vertices=0),
        raw_vertices=len(v),display_vertices=len(idx),triangles=len(faces),
        weighted=verified,support_layout="little-endian f64 weight, u8 strict flag in points.ply order")
    if verified:
        require(np.allclose(w@v["xyz"].astype(float),position["position"]["xyz_mm"],
                           rtol=8.e-8,atol=1.e-5),"quantized_centroid")
    # Exclude wall-clock durations from deterministic output.
    details=json.loads(dump(details))
    def deterministic(a):
        if isinstance(a,dict):return {k:deterministic(o) for k,o in a.items() if k not in ("ms","elapsed","elapsed_s")}
        if isinstance(a,list):return [deterministic(o) for o in a]
        return a
    details=deterministic(details)
    require(identity==raw_hash(samples),"mutated_raster")
    files["review.json"]=(dump(details)+"\n").encode("utf8")
    pack=lambda arr:base64.b64encode(arr.tobytes()).decode("ascii")
    require(v.itemsize==21 and weights.itemsize==9,"viewer_format")
    payload=dict(info=details,left=picture(l),right=picture(r),v=pack(v),selection=pack(weights),
                 triangles=pack(idx[faces].astype("<i4")))
    page=TEMPLATE.read_text(encoding="utf8")
    require(page.count("__OBSERVATION__")==1,"wrong_template")
    files["view.html"]=page.replace("__OBSERVATION__",safe_json(payload)).encode("utf8")
    return details,files

def allowed_output(destination,root=None):
    dest=Path(destination).resolve()
    deny=[HERE.parents[1]/n for n in ("01_code","datasets_external","teammate_field_kit","verification/teammate_field_kit")]
    if root is not None:deny.append(Path(root).resolve(strict=True))
    for p in deny:require(not dest.is_relative_to(p.resolve()),"read_only_tree")
    return dest

def write(folder,name,buf,check):
    f=folder/name
    require(f.resolve().parent==folder and not f.is_symlink(),"bad_product_path")
    if check:require(f.read_bytes()==buf,"changed_product_"+name)
    else:
        with f.open("xb") as out:out.write(buf)
    require(digest(f)==hashlib.sha256(buf).hexdigest(),"output_mismatch")
    return digest(f)

def bundle(folder,samples,cam,context,check=False):
    if not check:folder.mkdir(exist_ok=False)
    require(folder.is_dir() and not folder.is_symlink(),"invalid_product")
    details,files=inspect(samples,cam,context)
    hashes={n:write(folder,n,b,check) for n,b in files.items()}
    require({p.name for p in folder.iterdir()}==set(files),"undeclared_product")
    return dict(folder=folder.name,files=hashes,source=context,route=details["position"]["route"],
                vertices=details["raw_vertices"],faces=details["triangles"],
                geometry=details["shape"]["state"],inputs_sha=details["inputs_sha"])

def session(root,destination,check=False,indices=None):
    src=Path(root).resolve(strict=True)
    target=allowed_output(destination,src)
    manifest=checked(src)
    metadata=sources()
    entries=manifest["entries"]
    if check:
        require(not target.is_symlink() and target.is_dir(),"no_archive")
        existing=json.loads((target/"index.json").read_bytes())
        require(existing["format"]==VERSION and existing["source"]==manifest and
                existing["code"]==metadata and indices is None,"archive_mismatch")
        indices=existing["indices"]
    if indices is None:indices=list(range(len(entries)))
    require(indices==sorted(set(indices)) and len(indices)>0 and
        all(type(i) is int and 0<=i<len(entries) for i in indices),"invalid_indices")
    if not check:target.mkdir(parents=True,exist_ok=False)
    results=[]
    for i in indices:
        entry=entries[i]
        ctx=dict(scope="session",source=manifest["source"],transport=manifest["audit"]["transport"],
                 session_sha=manifest["session_sha"],index=i,**entry)
        samples=decode(src,entry)
        rec=bundle(target/f"pair_{i:05d}",samples,manifest["camera"],ctx,check)
        results.append(rec)
        print(rec["folder"],rec["route"],rec["vertices"],rec["faces"],flush=True)
    require(checked(src)==manifest and metadata==sources(),"changed_during_review")
    result=dict(format=VERSION,field_verified=False,code=metadata,source=manifest,indices=indices,results=results)
    # Last write is the only completion marker. Partial folders never qualify.
    require({p.name for p in target.iterdir()}=={r["folder"] for r in results}|({"index.json"} if check else set()),
            "unexpected_files")
    print(write(target,"index.json",(dump(result)+"\n").encode("utf8"),check),flush=True)
    return result

if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session",type=Path)
    g=parser.add_mutually_exclusive_group(required=True)
    g.add_argument("--out",type=Path,help="new directory outside the session")
    g.add_argument("--verify",type=Path,help="rebuild and check without writing")
    parser.add_argument("--indices",type=int,nargs="+",help="zero-based saved frame indices in receipt order")
    args=parser.parse_args()
    cv2.setNumThreads(1)
    session(args.session,args.out or args.verify,bool(args.verify),args.indices)
