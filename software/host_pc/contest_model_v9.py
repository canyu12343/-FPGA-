"""One measured cuboid with its original OSC9 burst. Export never changes the live source."""
import hashlib,json
from contest_record_v9 import save_sample,verify_sample,export_cloud,dump,sample_id
from contest_geometry_v9 import bound_model,camera_ok,measured_points
from contest_mesh_v9 import product,solid
from contest_inspect_v9 import render
from udp_contest_v9 import DTYPE
import numpy as np


def require(ok,msg):
    if not ok:raise ValueError(msg)


def name_of(model):
    g,cal,epoch,idx,tick,crc=model["frame_keys"][-1]
    return f"fit_{g:08x}_{idx:08x}_{tick:016x}_{model['n']:02d}"


def fingerprint(model):
    return hashlib.sha256(dump(model).encode("utf8")).hexdigest()


def wireframe(model):
    # Only edges of the fitted model. These vertices are not counted as measured depth points.
    lines=["# OSC9 fitted cuboid / mm, rectified left camera, +Y down",
           f"# end frame {model['last']}, samples {model['n']}, calibration {model['calib_id']:08x}",
           "o fitted_cuboid"]
    for xyz in model["corners_xyz_mm"]:
        lines.append("v "+" ".join(f"{a:.10f}" for a in xyz))
    for bit in (1,2,4):
        for i in range(8):
            if not i&bit:lines.append(f"l {i+1} {(i|bit)+1}")
    return ("\n".join(lines)+"\n").encode("ascii")


def save_bundle(session,frames,model,lock):
    from contest_audit_v9 import box_evidence
    require(lock and frames and bound_model(frames[-1],model),"no_frozen_fit")
    require(model.get("kind")=="box" and not model["field_verified"],"model_status")
    require([tuple(k) for k in model["frame_keys"]]==[sample_id(f) for f in frames],"model_burst")
    box_evidence(model,{sample_id(f):f for f in frames},cam=lock.cam)
    lock.check()
    camera_ok(lock.cam)
    require(lock.profile.calib_id==model["calib_id"] and lock.profile.epoch==frames[-1]["cfg_epoch"],"model_profile")
    name=name_of(model)
    folder=session.folder/name
    folder.mkdir(exist_ok=False)
    samples=[]
    for f in frames:
        key=save_sample(folder,f)
        samples.append(key)
    cloud=export_cloud(folder,"observed",frames[-1],lock.cam)
    surface,counts=product(frames[-1],model,lock.cam)
    with (folder/"surface.ply").open("xb") as stream:stream.write(surface)
    with (folder/"view.html").open("xb") as stream:stream.write(render(model,surface,counts,session.source))
    with (folder/"inferred.obj").open("xb") as stream:stream.write(solid(model))
    with (folder/"fit.obj").open("xb") as stream:stream.write(wireframe(model))
    hashes={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(folder.iterdir())}
    data=dict(format="OSC9-model-3",source=session.source,box=model,units="mm",camera=lock.cam,
              input_hashes=list(lock.signature),samples=samples,files=hashes,cloud=cloud,
              surface=counts,derived_from="Both PLY files use last-frame Q6. Surface uses the fitted mask. Both OBJ files are inferred.",
              field_accuracy_verified=False)
    encoded=(dump(data)+"\n").encode("utf8")
    lock.check()
    # Write the receipt last. A partial write must never qualify as a complete model.
    with (folder/"model.json").open("xb") as out:out.write(encoded)
    return dict(kind="saved_model",directory=name,sha256=hashlib.sha256(encoded).hexdigest(),fit_sha256=fingerprint(model),
                n=model["n"],frame=model["last"],points=cloud["points"],surface=counts)


def verify_bundle(root,action,box,cfg,by_key):
    from contest_audit_v9 import box_evidence
    name=name_of(box)
    require(action["directory"]==name and action["n"]==box["n"] and action["frame"]==box["last"],"model_identity")
    folder=root/name
    require(not folder.is_symlink() and folder.resolve().parent==root.resolve(),"model_path")
    manifest=(folder/"model.json").read_bytes()
    require(hashlib.sha256(manifest).hexdigest()==action["sha256"],"model_manifest")
    data=json.loads(manifest)
    require(data["format"] in ("OSC9-model-1","OSC9-model-2","OSC9-model-3") and data["units"]=="mm" and data["source"]==cfg["source"]
            and not data["field_accuracy_verified"] and data["input_hashes"]==cfg["input_hashes"]
            and data["camera"]==cfg["camera"] and data["box"]==box and not box.get("superseded")
            and not box["field_verified"],"model_profile")
    box_evidence(box,by_key,cfg.get("measurement_policy"),cfg["camera"])
    expected=[f"pair_{k[3]:08x}_{k[4]:016x}" for k in box["frame_keys"]]
    require(data["samples"]==expected and len(expected)==len(set(expected))==box["n"],"model_samples")
    files={"observed.ply","fit.obj"}|{n+ext for n in expected for ext in (".osc9",".json")}
    mesh=data["format"]!="OSC9-model-1"
    inspect=data["format"]=="OSC9-model-3"
    require(mesh==("surface" in action)==("surface" in data),"mesh_version")
    if mesh:files.update(("surface.ply","inferred.obj"))
    if inspect:files.add("view.html")
    require(set(data["files"])==files and {p.name for p in folder.iterdir()}==files|{"model.json"},"model_file_list")
    for name in files:
        p=folder/name
        require(p.resolve().parent==folder.resolve() and hashlib.sha256(p.read_bytes()).hexdigest()==data["files"][name],
                "model_content")
    for key,filename in zip(box["frame_keys"],expected):
        f=verify_sample(folder/(filename+".json"))
        original=by_key[tuple(key)]
        require(tuple(key)==sample_id(f) and all(f[k]==v for k,v in original.items()),"model_source")
    require(bound_model(f,box) and wireframe(box)==(folder/"fit.obj").read_bytes(),"wireframe")
    cam=cfg["camera"]
    camera_ok(cam)
    vertices=np.asarray(box["corners_xyz_mm"])
    uv=vertices[:,:2]/vertices[:,2:]*[cam["fx"],cam["fy"]]+[cam["cx"],cam["cy"]]
    require(np.allclose(uv,box["corners_px"],atol=1.e-6,rtol=0.),"model_projection")
    last=np.frombuffer((folder/(expected[-1]+".osc9")).read_bytes(),dtype=DTYPE).reshape(480,640)
    raster=dict(f,**{k:last[k] for k in DTYPE.names})
    if mesh:
        measured,counts=product(raster,box,cam)
        require(solid(box)==(folder/"inferred.obj").read_bytes(),"solid_fit")
        require(measured==(folder/"surface.ply").read_bytes() and counts==data["surface"]==action["surface"],
                "measured_surface")
        if inspect:
            require(render(box,measured,counts,cfg["source"])==(folder/"view.html").read_bytes(),"inspection_page")
    xyz,gray,q=measured_points(raster,cam,1)
    cloud=data["cloud"]
    require(cloud["ply"]=="observed.ply" and cloud["ply_sha256"]==data["files"]["observed.ply"] and
            len(xyz)==cloud["points"]==action["points"],"model_cloud")
    header,binary=(folder/"observed.ply").read_bytes().split(b"end_header\n",1)
    require(f"element vertex {len(xyz)}\n".encode() in header,"vertex_count")
    points=np.frombuffer(binary,dtype=np.dtype([("xyz","<f4",(3,)),("intensity","u1"),("code","<u2")]))
    require(np.array_equal(points["xyz"],xyz) and np.array_equal(points["intensity"],gray)
            and np.array_equal(points["code"],q),"model_points")
    return len(points)

