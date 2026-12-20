"""Evaluate edge localization against the projected development box only.

This module is excluded from all solver imports. No reference geometry enters
production. The results diagnose pixel bias separately from plane fitting.
"""
import argparse
from dev_cache import np,ctl,get,CACHE,OUT,json
import observed_cuboid_v9 as v
import cv2


def true_vertices(meta,cam,e):
    p,t=np.deg2rad([meta["pitch"],meta["yaw"]])
    n=np.array([0.,-np.cos(p),-np.sin(p)])
    x=np.array([1.,0.,0.])
    y=np.cross(n,x)
    u=np.cos(t)*x+np.sin(t)*y
    w=-np.sin(t)*x+np.cos(t)*y
    frame=np.column_stack((u,w,n))
    vertices=np.array([[i,j,k] for i in [-.5,.5] for j in [-.5,.5] for k in [-.5,.5]])
    points=(vertices*meta["truth"])@frame.T+[-e*cam[4],0.,meta["z"]]
    return points[:,:2]/points[:,2:]*cam[:2]+cam[2:4]


def scene(group,index,name):
    rec=json.loads((CACHE/group/"cases.json").read_text())["rows"][index]
    l,r,d,cam=get(group,rec)
    cam=tuple(cam.get(a,0.) for a in ("fx","fy","cx","cy","baseline_mm","d_cx"))
    pred=json.loads((OUT/f"fit_{name}_{group}/scenes.jsonl").read_text().splitlines()[index])
    if not pred["valid"]:raise ValueError("invalid_estimate")
    pose=pred["pose"]
    q=np.r_[pose["center_table_mm"],pose["yaw_rad"],pose["dims_xy_mm"],pred["pred"][2]]
    n=np.array(pose["plane_n"])
    e=np.cross(n,[1.,0.,0.])
    e/=np.linalg.norm(e)
    basis=np.column_stack((e,np.cross(n,e)))
    for eye,im in enumerate([l,r]):
        uv=v.project(q,n,pose["plane_d"],basis,cam,eye)
        ref=true_vertices(rec["info"],cam,eye)
        yield im,uv,ref


def summary(im,uv,ref):
    hull=cv2.convexHull(uv.astype("f"),returnPoints=False).ravel()
    for i,j in zip(hull,np.roll(hull,-1)):
        t=uv[j]-uv[i]
        p=uv[i]
        L=np.linalg.norm(t)
        normal=np.array([-t[1],t[0]])/L
        err=np.min((ref-p)@normal)
        f=np.linspace(.15,.85,80)
        pts=p+t*f[:,None]+normal*np.arange(-9,10)[:,None,None]
        gray=cv2.remap(im.astype("f"),pts.astype("f"),None,cv2.INTER_LINEAR)
        yield f"{i}-{j} {L:5.1f} {err:+5.2f} "+" ".join(f"{x:3.0f}" for x in gray.mean(1))


if __name__=="__main__":
    ap=argparse.ArgumentParser()
    ap.add_argument("group",choices=["texture","near_vga","photo"])
    ap.add_argument("indices",type=int,nargs="+")
    ap.add_argument("--name",default="h2")
    args=ap.parse_args()
    for i in args.indices:
        print(i,"corners length normal support error (px) sampled mean from -9 through +9")
        print("\n".join(summary(*next(scene(args.group,i,args.name)))))
