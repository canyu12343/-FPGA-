"""Development-only accuracy of the locator, independent analytic slab intersection for scoring."""
from pathlib import Path
import hashlib,itertools,sys,json,math
from datetime import datetime
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/"software/host_pc"))
from contest_locator_v9 import locate,cv2,np
from check_contest_stream import load,SMOKE,SIM
from report_io import sha
TRAIN=ROOT/"datasets_external/CubeRefine-R-CNN/data/train"
CACHE=SIM/"optical_train"
HERE=Path(__file__).resolve()
GROUPS=("near_vga","photo","texture")


def reference(info,cam,size):
    h,w=size
    a,t=np.deg2rad([info["pitch"],info["yaw"]])
    normal=np.array([0.,-np.cos(a),-np.sin(a)])
    ex=np.array([1.,0.,0.])
    orth=np.cross(normal,ex)
    R=np.column_stack((np.cos(t)*ex+np.sin(t)*orth,-np.sin(t)*ex+np.cos(t)*orth,normal))
    c=np.array([0.,0.,info["z"]])
    half=np.array(info["truth"])/2.
    corners=np.array(list(itertools.product((-1,1),repeat=3)))*half@R.T+c
    f=np.r_[cam["fx"],cam["fy"]]
    center=np.r_[cam["cx"],cam["cy"]]
    uv=corners[:,:2]/corners[:,2:]*f+center
    mi=np.maximum(np.floor(uv.min(0)).astype(int),0)
    ma=np.minimum(np.ceil(uv.max(0)).astype(int),[w-1,h-1])
    y,x=np.mgrid[mi[1]:ma[1]+1,mi[0]:ma[0]+1]
    rays=np.c_[(x.ravel()-center[0])/f[0],(y.ravel()-center[1])/f[1],np.ones(x.size)]
    # Orthogonal ray-box slab interval, including grazing rays.
    d=rays@R
    denom=np.where(abs(d)<1e-13,1e-13,d)
    near=(c@R-half)/denom
    far=(c@R+half)/denom
    first=np.minimum(near,far).max(1)
    last=np.maximum(near,far).min(1)
    visible=(first<=last)&(first>0)
    points=rays[visible]*first[visible,None]
    xyz=points.mean(0)
    uv=xyz[:2]/xyz[2]*f+center
    return normal,xyz,uv,np.r_[mi,ma]


def score(result,info,cam,size):
    if not result["found"]:return dict(pass_roi=False)
    nt,xyz,uv,rect=reference(info,cam,size)
    box=np.asarray(result["box"])
    area=lambda r:np.prod(np.maximum(0,r[2:]-r[:2]+1))
    overlap=area(np.r_[np.maximum(rect[:2],box[:2]),np.minimum(rect[2:],box[2:])])
    iou=overlap/(area(rect)+area(box)-overlap)
    offset=float(np.linalg.norm(np.array(result["xyz_mm"])-xyz))
    return dict(iou=float(iou),pass_roi=bool(iou>=.5),
                norm_deg=math.degrees(math.acos(np.clip(nt@result["n"],-1.,1.))),
                surface_3d_error_mm=offset,surface_depth_error_mm=abs(float(result["xyz_mm"][2]-xyz[2])),
                surface_2d_error_px=float(np.linalg.norm([result["u"],result["v"]]-uv)),
                reference_xyz=xyz.tolist(),reference_box=rect.tolist())


def stats(items):
    st=dict(n=len(items),found=sum(r["fit"]["found"] for r in items),iou50=sum(r["score"]["pass_roi"] for r in items))
    for key in ("iou","norm_deg","surface_3d_error_mm","surface_depth_error_mm","surface_2d_error_px","ms"):
        source="fit" if key=="ms" else "score"
        v=[r[source][key] for r in items if key in r[source]]
        if v:st[key]=np.percentile(v,[50,95]).tolist()
    return st


def test():
    cam=dict(fx=586.,fy=586.,cx=320.,cy=240.,baseline_mm=30.4,d_cx=0.)
    q=np.full((480,640),768,dtype="u2")
    conf=np.full_like(q,2,dtype="u1")
    assert not locate(q,conf,cam)["found"] and not locate(q,np.zeros_like(conf),cam)["found"]
    y,x=np.mgrid[:480,:640]
    q=np.rint((y*.067+7)*64).astype("u2")
    assert not locate(q,conf,cam)["found"]
    q[145:279,165:350]+=np.uint16(5*64)
    q[:,:92]=np.uint16(3*64)
    raw=locate(q,conf,cam)
    assert raw["found"] and max(abs(np.array(raw["box"])-[165,145,349,278]))<=2
    conf[140:300,150:380]=18
    assert not locate(q,conf,cam)["found"]
    print("PASS empty scene, unsupported wall, invalid depth, desk, wall contamination and filled points")


def run():
    allowed={p.parent.name for p in TRAIN.glob("*/annotations.json")}
    assert len(allowed)==10
    proof=dict(only_development=True,description="Visible surface centroid and 2D footprint. No dimensional claim.",
               sources={},groups={})
    for p in [HERE,ROOT/"software/host_pc/contest_locator_v9.py",ROOT/"software/host_pc/udp_contest_v9.py",ROOT/"software/host_pc/contest_geometry_v9.py"]:
        proof["sources"][p.relative_to(ROOT).as_posix()]=sha(p)
    for group in GROUPS:
        d=CACHE/group
        meta=d/"cases.json"
        proof["sources"][meta.relative_to(ROOT).as_posix()]=sha(meta)
        rows=json.loads(meta.read_bytes())["rows"]
        assert len(rows)==40 and {a["info"]["scene"] for a in rows}==allowed
        items=[]
        for i,r in enumerate(rows):
            assert r["file"]==f"view_{i:03d}.npz"
            path=d/r["file"]
            assert sha(path)==r["sha256"]
            with np.load(path,allow_pickle=False) as z:
                q,c=z["q"],z["conf"]
                result=locate(q,c,r["cam"],(z["left"],z["right"]))
            items.append(dict(index=i,z=r["info"]["z"],fit=result,score=score(result,r["info"],r["cam"],q.shape)))
        proof["groups"][group]=dict(summary=stats(items),cases=items)
        print(group,stats(items))
        if group=="near_vga":
            f=load()
            first=rows[0]
            result=locate(f["disp_q"],f["conf"],first["cam"],(f["left"],f["right"]))
            proof["rtl"]=dict(fixture=SMOKE,crc32=f["crc32"],fit=result,
                score=score(result,first["info"],first["cam"],f["disp_q"].shape))
            print("RTL dev",proof["rtl"]["score"])
    out=ROOT/"verification/board_test_kit/results_v9"/("locator_dev_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f")+".json")
    with out.open("x",encoding="utf8") as stream:json.dump(proof,stream,indent=2,allow_nan=False)
    print(out)


if __name__=="__main__":
    test()
    if "--development" in sys.argv:run()
