"""Train geometry only, raw-source invariants and independent mesh checks."""
from compare_runtime_fit import ROOT,OUT,manifests,inputs,np,measure_box_v9,measurement_gate,cv2,sha
from contest_geometry_v9 import box_pose
from contest_mesh_v9 import visible,product,solid,VERTEX,FACE
from contest_inspect_v9 import render
from contest_record_v9 import sample_id
from contest_view_v9 import PointView,Dashboard
from udp_contest_v9 import reliable
import sys,zlib,json


def fixture():
    item=manifests()["near_vga"][1][11]
    l,r,q,c=inputs("near_vga",11,item)
    cam=item["cam"]
    raw=measure_box_v9(l,r,q,**cam,conf_u8=c,numeric="cached")
    assert measurement_gate(raw,q.shape).get("valid") and raw.get("publishable")
    frame=dict(frame_id=11,width=640,height=480,calib_id=int(item["sha256"][:8],16),cfg_epoch=0,generation=0,
               crc32=zlib.crc32(q.tobytes()),certificate=dict(tick=0),disp_q=q,conf=c,left=l,right=r)
    model=dict(last=11,tick=0,calib_id=frame["calib_id"],n=1,frame_keys=[sample_id(frame)],
               source="simulation",dimensions_mm=[float(raw[k]) for k in ("L_mm","W_mm","H_mm")],
               **box_pose(raw,cam))
    return item,cam,frame,model


def verify(frame,cam,v,ids):
    assert np.all(reliable(v["q"],v["conf"]))
    y,x=v["v"].astype(int),v["u"].astype(int)
    assert len(np.unique(y*frame["width"]+x))==len(v)
    for label,raw in (("conf","conf"),("q","disp_q"),("gray","left")):
        assert np.array_equal(v[label],frame[raw][y,x])
    z=cam["fx"]*cam["baseline_mm"]/(v["q"].astype(float)/64.-cam["d_cx"])
    ref=np.column_stack(((x-cam["cx"])*z/cam["fx"],(y-cam["cy"])*z/cam["fy"],z))
    assert np.allclose(ref,v["xyz"],atol=1.e-4,rtol=2.e-7)
    assert np.all((ids>=0)&(ids<len(v)))
    assert (np.ptp(x[ids],axis=1)==1).all() and (np.ptp(y[ids],axis=1)==1).all()
    assert (np.ptp(v["side"][ids],axis=1)==0).all()
    tri=v["xyz"][ids].astype(float)
    normal=np.cross(tri[:,1]-tri[:,0],tri[:,2]-tri[:,0])
    assert (np.sum(normal*tri[:,0],axis=1)<0).all()
    assert len(np.unique(np.sort(ids,axis=1),axis=0))==len(ids)


def check_solid(raw,model):
    lines=raw.decode("ascii").splitlines()
    p=np.array([[float(v) for v in r.split()[1:]] for r in lines if r.startswith("v ")])
    f=np.array([[int(v)-1 for v in r.split()[1:]] for r in lines if r.startswith("f ")])
    assert p.shape==(8,3) and f.shape==(6,4) and np.allclose(p,model["corners_xyz_mm"])
    edges={}
    volume=0.
    for loop in f:
        for i,j in zip(loop,np.roll(loop,-1)):
            assert i^j in (1,2,4)
            edges[i,j]=edges.get((i,j),0)+1
        a,b,c,d=p[loop]
        n=np.cross(b-a,c-a)
        assert n@(a-p.mean(0))>0 and abs(n@(d-a))<1.e-5
        volume+=(np.cross(a,b)@c+np.cross(a,c)@d)/6
    assert len(edges)==24 and all(edges[j,i]==1 for i,j in edges)
    assert np.isclose(volume,np.prod(model["dimensions_mm"]),rtol=1.e-7)


def check(export):
    item,cam,f,model=fixture()
    v,ids,info=visible(f,model,cam)
    assert len(v)>1000 and len(ids)>1000
    verify(f,cam,v,ids)
    ply,stats=product(f,model,cam)
    head,body=ply.split(b"end_header\n",1)
    vertices=np.frombuffer(body,dtype=VERTEX,count=len(v))
    faces=np.frombuffer(body,dtype=FACE,offset=v.nbytes)
    assert stats==info and np.array_equal(vertices,v) and np.array_equal(faces["indices"],ids)
    assert (faces["n"]==3).all() and b"binary_little_endian" in head
    obj=solid(model)
    check_solid(obj,model)
    flags=f["conf"].copy()
    center=int(np.median(v["u"]))
    flags[:,center-1:center+2]=18
    variant=dict(f,conf=flags)
    reduced,tri,_=visible(variant,model,cam)
    assert 0<len(reduced)<len(v) and (abs(reduced["u"].astype(int)-center)>1).all()
    verify(variant,cam,reduced,tri)
    # No usable evidence must yield an empty measured surface, never a copy of the six-sided fit.
    none,tri,empty=visible(dict(f,conf=flags*0),model,cam)
    assert len(none)==len(tri)==0 and empty["state"]=="insufficient_surface_evidence"
    for a,m,c in [(dict(f,frame_id=12),model,cam),(f,dict(model,superseded=True),cam),
                  (f,model,dict(cam,cx=cam["cx"]+1)),(f,dict(model,dimensions_mm=[1.,2.,3.]),cam)]:
        try:visible(a,m,c)
        except ValueError:pass
        else:raise AssertionError("unbound mesh")
    view=PointView()
    view.focus(model,cam)
    view.turn(.85,.02)
    view.surface_only=True
    dash=Dashboard(cam)
    screen=view.draw(f,dash,step=1,simulation=True,model=model)
    assert np.array_equal(v,view.surface_cache[3])
    view.surface_only=False
    view.draw(f,dash,step=1,simulation=True,model=model)
    cache=view.cloud_cache
    view.turn(.02,0)
    view.draw(f,dash,step=1,simulation=True,model=model)
    assert view.cloud_cache is cache and cache[0] is f
    view.draw(f,dash,step=2,simulation=True,model=model)
    assert view.cloud_cache is not cache
    view.draw(None,dash)
    assert view.surface_cache is view.cloud_cache is view.pivot is None and not view.surface_only
    page=render(model,ply,stats,"train")
    assert b'"simulation":true' in page and b"__OSC9_DATA__" not in page
    assert b"fetch(" not in page and b"<script src" not in page
    try:render(model,ply[:-1],stats,"train")
    except ValueError:pass
    else:raise AssertionError("truncated surface")
    if export:
        from contest_model_v9 import wireframe
        from zipfile import ZipFile,ZIP_DEFLATED,ZipInfo
        ok,image=cv2.imencode(".png",screen)
        assert ok
        example=OUT/"surface_train_011.png"
        if not example.exists():example.write_bytes(image.tobytes())
        assert example.read_bytes()==image.tobytes()
        note=("SYNTHETIC DEVELOPMENT DATA ONLY. No physical calibration or actual camera.\n"
              "Parcel3D training proportions projected into nominal rectified VGA stereo.\n"
              "surface.ply is selected only from trusted golden-model Q6 in the final frame.\n"
              "fit.obj and inferred.obj are the geometric proposal, including unobserved faces.\n"
              "Units mm. X right, Y down, Z forward. No field accuracy claim.\n")
        meta=dict(synthetic=True,observed_on_hardware=False,source_sha256=item["sha256"],
                  description=note,cam=cam,dimensions_mm=model["dimensions_mm"],surface=stats)
        files={"README.txt":note.encode(),"surface.ply":ply,"fit.obj":wireframe(model),
               "inferred.obj":obj,"view.png":image.tobytes(),"info.json":json.dumps(meta,indent=2).encode()}
        target=OUT/"TRAIN_011_model_demo.zip"
        if not target.exists():
            with ZipFile(target,"x",compression=ZIP_DEFLATED) as z:
                for path,b in files.items():z.writestr(ZipInfo(path),b,compress_type=ZIP_DEFLATED)
        with ZipFile(target) as z:
            assert {k:z.read(k) for k in z.namelist()}==files
        print(target,sha(target))
        single=OUT/"TRAIN_011_3D.html"
        if not single.exists():
            with single.open("xb") as f:f.write(page)
        assert single.read_bytes()==page
        files["view.html"]=page
        target=OUT/"TRAIN_011_3D.zip"
        if not target.exists():
            with ZipFile(target,"x",compression=ZIP_DEFLATED) as z:
                for path,b in files.items():z.writestr(ZipInfo(path),b,compress_type=ZIP_DEFLATED)
        with ZipFile(target) as z:
            assert z.testzip() is None and {k:z.read(k) for k in z.namelist()}==files
        print(single,sha(single))
        print(target,sha(target))
    print("PASS raw Q6 provenance, facing triangles, holes, missing data, closed inferred solid and volume",stats)


if __name__=="__main__":
    cv2.setNumThreads(1)
    check("--export" in sys.argv)
