"""Rasterize only scene geometry. No labelled box corners/masks reach the solver."""
import json
import numpy as np


def obj(path):
    v,f=[],[]
    for line in path.read_text(encoding="utf8").splitlines():
        if line.startswith("v "):
            v.append(list(map(float,line.split()[1:4])))
        elif line.startswith("f "):
            ids=[int(x.split("/")[0]) for x in line.split()[1:]]
            ids=[x-1 if x>0 else len(v)+x for x in ids]
            for i in range(1,len(ids)-1):
                f.append((ids[0],ids[i],ids[i+1]))
    return np.asarray(v),np.asarray(f)


def render(xyz,faces,K,shape):
    f,cx,cy=K
    assert np.min(xyz[:,2])>0
    h,w=shape
    uv=xyz[:,:2]/xyz[:,2:]*f+[cx,cy]
    inv=np.zeros(shape,float)
    shading=np.full(shape,54,np.uint8)
    tri=uv[faces]
    nn=np.cross(xyz[faces[:,1]]-xyz[faces[:,0]],xyz[faces[:,2]]-xyz[faces[:,0]])
    lum=125+100*np.abs(nn[:,2])/np.maximum(np.linalg.norm(nn,axis=1),1.e-15)
    z=1/xyz[:,2]
    for i,((a,b),(c,d),(e,g)) in enumerate(tri):
        den=(d-g)*(a-e)+(e-c)*(b-g)
        if abs(den)<1.e-10:continue
        x0=max(int(np.ceil(min(a,c,e))),0)
        x1=min(int(np.floor(max(a,c,e)))+1,w)
        y0=max(int(np.ceil(min(b,d,g))),0)
        y1=min(int(np.floor(max(b,d,g)))+1,h)
        if x1<=x0 or y1<=y0:continue
        sl=np.s_[y0:y1,x0:x1]
        x=np.arange(x0,x1)-e
        y=np.arange(y0,y1)[:,None]-g
        u=((d-g)*x+(e-c)*y)/den
        v=((g-b)*x+(a-e)*y)/den
        t=1-u-v
        z0,z1,z2=z[faces[i]]
        iz=u*z0+v*z1+t*z2
        visible=(u>=-1e-8)&(v>=-1e-8)&(t>=-1e-8)&(iz>inv[sl])
        inv[sl][visible]=iz[visible]
        shading[sl][visible]=lum[i]
    return inv,shading


def load(path):
    js=json.loads(path.read_text(encoding="utf8"))
    assert len(js["annotations"])==1
    a=js["annotations"][0]
    im=js["images"][0]
    shape=(im["height"],im["width"])
    f,cx,cy=K=a["K"]
    v,faces=obj(path.parent/"model/model.obj")
    R=np.diag([-1.,-1.,1.])@np.array(a["rot_mat"])
    xyz=(v@R.T+np.array(a["trans_mat"])*[-1,-1,1])*1000
    # A virtual support tangent to the lowest mesh point. The source has
    # no observed depth of the background and no physical second camera.
    n=R[:,1]
    b=-np.min(xyz@n)
    if b<=0 or n[1]>=0:raise ValueError("invalid_gravity")
    y,x=np.indices(shape)
    desk=-(n[0]*(x-cx)/f+n[1]*(y-cy)/f+n[2])/b
    B=30.4
    inv,l=render(xyz,faces,K,shape)
    _,r=render(xyz-[B,0,0],faces,K,shape)
    q=np.rint(64*f*B*np.maximum(inv,desk))
    q=np.where((q>0)&(q<65535),q,0).astype(np.uint16)
    y,x=np.nonzero(inv)
    box=np.array([x.min(),y.min(),np.ptp(x)+1,np.ptp(y)+1])
    dims=a["pose"]["dimensions"]
    gt=sorted([dims["length"]*1000,dims["width"]*1000],reverse=True)+[dims["height"]*1000]
    return (l,r,q,dict(fx=f,fy=f,cx=cx,cy=cy,baseline_mm=B)),dict(
        gt=gt,normal=n,category=a["category_id"],bbox_delta=int(np.max(abs(box-a["bbox"]))),
        distance=float(np.median(1/inv[y,x])),aspect=gt[0]/gt[1],yaw=float(np.degrees(np.arctan2(R[2,0],R[0,0]))))

