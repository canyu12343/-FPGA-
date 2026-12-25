"""Prepare a small read-only development diagnostic. No inference or held inputs."""
import sys,base64
from dev_cache import np,ctl,json,CACHE,OUT,get
from edge_diagnose import true_vertices
from silhouette_v71 import project
import cv2
sys.path.append(str(ctl.ROOT/"datasets_external"))
from inspect_datasets import load_mosd_pcd

def bytes64(a):return base64.b64encode(np.ascontiguousarray(a)).decode("ascii")


def stereo(group,idx):
    meta=json.loads((CACHE/group/"cases.json").read_text())["rows"][idx]
    l,r,q,cam=get(group,meta)
    cam=tuple(cam.get(k,0.) for k in ("fx","fy","cx","cy","baseline_mm","d_cx"))
    row=json.loads((OUT/f"fit_j_{group}/scenes.jsonl").read_text().splitlines()[idx])
    assert row["scene"]==meta["info"]["scene"] and row["truth"]==meta["info"]["truth"]
    pose=row["pose"]
    a=np.r_[pose["center_table_mm"],pose["yaw_rad"],pose["dims_xy_mm"],row["pred"][2]]
    n=np.array(pose["plane_n"])
    ex=np.cross(n,[1.,0.,0.])
    ex/=np.linalg.norm(ex)
    basis=np.column_stack((ex,np.cross(n,ex)))
    w,h=176,132
    x,y=(q.shape[1]-w)//2-8,(q.shape[0]-h)//2
    roi=np.s_[y:y+h,x:x+w]
    def hull(uv):
        return np.round(cv2.convexHull(uv.astype("f"))[:,0,:]-[x-.5,y-.5],2).tolist()
    gt=[hull(true_vertices(meta["info"],cam,i)) for i in range(2)]
    fit=[hull(project(a,n,pose["plane_d"],basis,cam,i)) for i in range(2)]
    data=dict(group=group,index=idx,shape=[w,h],dist=row["z"],pitch=row["pitch"],scene=row["scene"][:8],
              truth=row["truth"],measured=row["pred"],err=row["err"],passed=row["passed"],
              gt=gt,fit=fit,views=[bytes64(l[roi]),bytes64(r[roi]),bytes64(q[roi].astype("<u2"))])
    return data


def real():
    folder=ctl.ROOT/"datasets_external/mOSD/learn"
    example=load_mosd_pcd(folder/"learn0.pcd")
    bgr=example["bgr"].reshape(480,640,3)
    lbl=example["label"].reshape(480,640)
    assert np.max(lbl)<=255
    pred=next(x for x in map(json.loads,(ctl.ROOT/"board_test_kit/results_v7/external_geo_01/dev4.jsonl").read_text().splitlines())
              if x["pool"]=="mosd" and x["scene"]=="learn0")
    return dict(group="mOSD",rgb=bytes64(bgr[::2,::2,::-1]),mask=bytes64(lbl[::2,::2].astype("u1")),
                iou=pred["desk_iou"],angle=pred["normal_deg"])


if __name__=="__main__":
    data=dict(real=real(),demo=[stereo("photo",0),stereo("photo",17),stereo("texture",24)])
    (ctl.ROOT/".sim_out/v9/demo.json").write_text(json.dumps(data,separators=(",",":")),encoding="ascii")
