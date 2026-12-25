"""One-factor diagnostic for Parcel3D train only. Compare nominal 3-D annotation
corner renderings against already measured native meshes. Metrics always use
the same labelled physical dimensions. No estimator can see the corners.
"""
import argparse, shutil
import dev_control as ctl
from dev_cache import np, json, OUT, CACHE, save, sha, Path
from observed_cuboid_v9 import measure


def generate(path):
    assert path.parent.parent.resolve()==ctl.TRAIN.resolve() and path.name=="annotations.json"
    scene=json.loads(path.read_text(encoding="utf8"))
    a=scene["annotations"][0]
    info=scene["images"][0]
    K=a["K"]
    f,cx,cy=K
    shape=(info["height"],info["width"])
    # The image-space corner ordering differs from pose.keypoints3d.
    xyz=np.array(a["keypoints3d"]).reshape((8,3))*[-1000.,-1000.,1000.]
    dots=xyz[:,:2]/xyz[:,2:]*f+[cx,cy]
    proj=float(abs(dots-np.array(a["keypoints"]).reshape(8,2)).max())
    corners=xyz[[0,2,3,1,4,6,7,5]]
    edges=corners[[1,2,4]]-corners[0]
    sizes=np.linalg.norm(edges,axis=1)
    axes=edges/sizes[:,None]
    normal=-axes[1]
    orth=float(np.max(abs(axes@axes.T-np.eye(3))))
    dims=a["pose"]["dimensions"]
    target=np.array([dims[k]*1000. for k in ("width","height","length")])
    err=float(abs(sizes-target).max())
    if proj>.2 or err>.25 or orth>.003 or normal[1]>=0:raise ValueError((path.name,proj,err,orth,normal))
    # Mean roof-to-base vector reduces rounding error of 0.1 mm annotations.
    normal=xyz[[0,2,4,6]].mean(0)-xyz[[3,1,7,5]].mean(0)
    normal/=np.linalg.norm(normal)
    b=float(-np.mean(xyz[[1,3,5,7]]@normal))
    rays=ctl.rays_for(shape,f,f,cx,cy)
    desk=-(rays@normal)/b
    quads=[[0,1,3,2],[4,5,7,6],[0,2,6,4],[1,3,7,5],[0,1,5,4],[2,3,7,6]]
    faces=np.array([[w[0],w[1],w[2]] for w in quads]+[[w[0],w[2],w[3]] for w in quads])
    B=30.4
    inv,l=ctl.parcel.render(corners,faces,K,shape)
    _,r=ctl.parcel.render(corners-[B,0,0],faces,K,shape)
    q=np.rint(64*f*B*np.maximum(inv,desk))
    q=np.where((q>0)&(q<65535),q,0).astype('uint16')
    both=np.vstack([dots,dots-np.column_stack([f*B/xyz[:,2],np.zeros(8)])])
    margin=float(min(both.min(),(np.array(shape[::-1])-1-both).min()))
    model=path.parent/"model/model.obj"
    v,_=ctl.parcel.obj(model)
    mesh_h=float(np.ptp(v[:,1]))*1000.
    truth=[*sorted(target[[0,2]],reverse=True),target[1]]
    info=dict(scene=path.parent.name,truth=truth,mesh_height=mesh_h,category=a["category_id"],margin_px=margin,
              projection_px=proj,dimension_residual_mm=err,orthogonality=orth,normal=normal.tolist(),plane_d=b,
              z_median=float(np.median(1/inv[inv>0])),image_size=list(shape[::-1]))
    return (l,r,q,dict(fx=f,fy=f,cx=cx,cy=cy,baseline_mm=B)),info


def run(name):
    assert name.isalnum()
    records=sorted(ctl.TRAIN.glob("*/annotations.json"))
    assert len(records)==10
    methods={"matched_joint":lambda l,r,q,**kw:ctl.measure_box_v6(l,r,q,mode="joint_H",z_min_mm=120,z_max_mm=4500,**kw),
             "base":ctl.measure_box_v7,"lsingle":measure}
    native={m:OUT/f"fit_{m}_mesh/scenes.jsonl" for m in methods}
    paths=[Path(__file__),Path(ctl.__file__),Path(ctl.parcel.__file__),*records,*(f.parent/"model/model.obj" for f in records),
           *sorted((ctl.ROOT/"software/host_pc").glob("*.py")),*native.values()]
    def signature():return {p.relative_to(ctl.ROOT).as_posix():sha(p) for p in paths}
    hashes=signature()
    old={m:[json.loads(s) for s in p.read_text().splitlines()] for m,p in native.items()}
    for m in methods:
        for k,v in json.loads((native[m].parent/"manifest.json").read_text())["sources"].items():
            if k in ("metrology_v6.py","metrology_v7.py","metrology_v5.py","surface_geometry_v7.py","plane_model_v7.py") or (
                   m=="lsingle" and k in ("observed_cuboid_v9.py","contour_psf_v9.py","desk_contrast_v9.py","contour_likelihood_v9.py","plane_alignment_v9.py")):
                assert v==hashes["software/host_pc/"+k],k
    dest=OUT/("nominal_"+name)
    dest.mkdir()
    shutil.copyfile(__file__,dest/"train_nominal.py")
    save(dest/"sources.json",hashes)
    rows=[]
    with (dest/"cases.jsonl").open("x",encoding="utf8") as f:
        for i,p in enumerate(records):
            (l,r,q,kw),a=generate(p)
            item=dict(index=i,**a,methods={})
            for m,solve in methods.items():
                prev=old[m][i]
                assert prev["scene"]==a["scene"] and np.allclose(prev["truth"],a["truth"])
                try:result=solve(l.copy(),r.copy(),q.copy(),**kw)
                except (ValueError,IndexError,np.linalg.LinAlgError) as exc:
                    if m=="lsingle":raise
                    result=dict(valid=False,reject_reason=str(exc))
                row=dict(valid=bool(result["valid"]),reason=result.get("reject_reason"),release=bool(result.get("publishable",False)))
                if result["valid"]:
                    pred=np.array([result[k] for k in ("L_mm","W_mm","H_mm")],float)
                    ratio=pred/a["truth"]
                    row.update(pred=pred.tolist(),err=(100*(np.r_[ratio,ratio.prod()]-1)).tolist())
                item["methods"][m]=row
            print(json.dumps(item,allow_nan=False),file=f,flush=True)
            rows.append(item)
            print(i,round(item["margin_px"],1),*(round(max(map(abs,y["err"])),2) if y["valid"] else y["reason"] for y in item["methods"].values()),flush=True)
    assert signature()==hashes
    summary={m:dict(n=len(rows),solved=sum(x["methods"][m]["valid"] for x in rows)) for m in methods}
    save(dest/"done.json",dict(summary=summary,source=sha(dest/"sources.json"),records=sha(dest/"cases.jsonl")))
    print("PASS",summary)


if __name__=="__main__":
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("name")
    run(ap.parse_args().name)
