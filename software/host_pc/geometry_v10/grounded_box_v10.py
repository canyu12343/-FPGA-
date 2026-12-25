"""Expose only measured faces of a current, desk-supported box.

No measurements are read from reference meshes. The model geometry is in
baseline units. A measured surface must face both cameras, contain a
spatially distributed set of actual Q6 points and have relief over the desk.
"""
import numpy as np
import cv2
from . import box_table_v10 as table
from . import box_support_v10 as sup
from .box_optics_v10 import rail

EDGES=np.array([[0,1],[1,2],[2,3],[3,0],[4,5],[5,6],[6,7],[7,4],[0,4],[1,5],[2,6],[3,7]])
FACES=tuple(np.array([i,(i+1)%4,(i+1)%4+4,i+4]) for i in range(4))+(np.arange(4),)

def project(vertices,cam,e=0):
    v=vertices[:,:2]-np.array([e,0.])
    return cam.origin+cam.focal*v/vertices[:,2:]-np.array([cam.dc*e,0.])

def samples(g,p,noise):
    j,i=np.nonzero((g>80)&(g<6144))
    d=g[j,i]/64.
    x=3*i;y=3*j
    ground=p[0]*x+p[1]*y+p[2]
    valid=(x>d+3)&(ground>1.)&(d-ground>max(.095,noise*1.10))
    return np.column_stack((x[valid],y[valid],d[valid]))

def footprint(q,im,cam,tol):
    # A closed quadrilateral in each eye. A small inner margin removes
    # points that straddle the background or an adjacent panel.
    idx=None
    for eye,poly in enumerate(im):
        contour=poly.astype('f')
        area=abs(cv2.contourArea(contour))
        side=np.linalg.norm(poly-np.roll(poly,1,axis=0),axis=1)
        if area<140 or area/max(side)<5.0:return
        orig=np.array([q[:,0]-q[:,2]*eye,q[:,1]]).T
        a=np.roll(poly,-1,axis=0)-poly
        w=np.stack((-a[:,1],a[:,0]),axis=1)/np.linalg.norm(a,axis=1)[:,None]
        if (poly.mean(0)-poly[0])@w[0]<0:w=-w
        good=(orig@w.T>(w*poly).sum(1)[None,:]+tol).all(1)
        idx=good if idx is None else (idx&good)
        if idx.sum()<20:return
    return idx

def evidence(V,pixels,pts,xyz,k,cam,noise):
    face=FACES[k]
    a,b,c,d=V[face]
    n=np.cross(b-a,d-a)
    n/=np.linalg.norm(n)
    if n@(V.mean(0)-a)<0:n=-n
    offset=float(a@n)
    if min(offset,offset-n[0])<=.018*a[2]:return
    projected=[pair[face] for pair in pixels]
    mask=footprint(pts,projected,cam,1.5)
    if mask is None:return
    u,v=b-a,d-a
    length,width=np.linalg.norm(u),np.linalg.norm(v)
    x=xyz[mask]-a
    coord=np.column_stack((x@u/(length**2),x@v/(width**2)))
    observations=pts[mask]
    pred=((observations[:,:2]-cam.origin)/cam.focal)@n[:2]+n[2]
    err=abs(cam.fx*pred/offset+cam.dc-observations[:,2])
    gate=(err<=np.maximum(max(.4,2.6*noise),.015*observations[:,2]))
    gate&=(coord>=-.035).all(1)&(coord<=1.035).all(1)
    total=int(gate.sum())
    if total<20 or total<.34*len(gate):return
    s=coord[gate]
    cell=np.clip((s*[8,5]).astype(int),[0,0],[7,4])
    coverage=np.unique(cell[:,0]+8*cell[:,1]).size/40.
    if coverage<.30 or min(np.ptp(s,axis=0))<.50:return
    return dict(ids=face.copy(),axis=n,count=total,distance=offset,coverage=coverage,
                res=float(np.median(err[gate])),samples=observations[gate],index=k)

def point_list(section,limit):
    pts=section["samples"]
    ids=np.linspace(0,len(pts)-1,min(len(pts),limit),dtype=int)
    return np.rint(pts[ids]*[1.,1.,64.]).astype(int).tolist()

def geometry(g,eyes,data,cam):
    failure=lambda reason:(None,reason)
    if "pose" not in data:return failure(data.get("reason","missing"))
    T=data["table"]
    if data['edges']<3 or data["cost"]>12. or data["coverage"]<.38:return failure("support")
    V=np.array(data["xyz"])
    if V.shape!=(8,3) or not np.isfinite(V).all() or V[:,2].min()<=cam.fx/96.:return failure("range")
    u,v=(project(V,cam,e) for e in range(2))
    if min(u.min(),v.min())<6 or (np.maximum(u,v)>[633.,473.]).any():return failure("clipped")
    pts=samples(g,T["plane"],T["spread"])
    if len(pts)<48:return failure("no_relief")
    x=(pts[:,:2]-cam.origin)/cam.focal
    xyz=np.column_stack((x,np.ones(len(x))))*(cam.fx/(pts[:,2:]-cam.dc))
    surfaces=[evidence(V,(u,v),pts,xyz,k,cam,T["spread"]) for k in range(5)]
    vertical=[s for s in surfaces[:4] if s is not None and s['count']>=48 and s['coverage']>=.425]
    if not vertical:return failure("no_front")
    base=max(vertical,key=lambda a:a["count"]*a["coverage"])
    axis=base['axis']
    order=base["ids"]
    if np.cross(V[order[1]]-V[order[0]],V[order[3]]-V[order[0]])@axis<0:
        order=order[[1,0,3,2]]
    Q=V[order]
    k=base['index']
    depth=float((V@axis).max()-base['distance'])
    rear=Q+depth*axis
    other=np.argmin(np.linalg.norm(rear[:,None]-V,axis=2),axis=1)
    if np.linalg.norm(V[other]-rear)>.0001:return failure("nonrigid")
    hits=[]
    # Recheck edges at the final pose, including the internal crease.
    for e,p in enumerate((u,v)):
        _,_,_,count=rail(eyes[e],p,np.zeros((8,2,6)),EDGES,None,1)
        hits.append({frozenset(edge):int(n) for edge,n in zip(EDGES,count)})
    def marks(a,b):return sum(int(h[frozenset((a,b))]>=10) for h in hits)
    flags=[marks(a,b) for a,b in zip(order,np.roll(order,-1))]
    if flags.count(2)<2:return failure("unconfirmed_edges")
    panel=[]
    for s in surfaces:
        if not s or s is base:continue
        shared=set(order)&set(s['ids'])
        for j in range(4):
            if shared=={order[j],order[(j+1)%4]}:break
        else:continue
        back_ok=marks(other[j],other[(j+1)%4])==2
        t=(s["samples"][:,:2]-cam.origin)/cam.focal
        X=np.column_stack((t,np.ones(len(t))))*(cam.fx/(s["samples"][:,2:]-cam.dc))
        extent=((X-Q[0])@axis)/depth
        back_ok&=bool(np.sum(extent>.70)>=4 and np.ptp(extent)>.55)
        panel.append(dict(k=j,back=back_ok,n=s["count"],coverage=round(s["coverage"],3),
                    points=point_list(s,850),distance=depth,kind="top" if j==0 else "side"))
    panel.sort(key=lambda p:(p["back"],p["coverage"]*p["n"]),reverse=True)
    dims=np.linalg.norm(Q[[1,3]]-Q[:1],axis=1)
    if min(dims)<=.05 or depth<=.05:return failure("size")
    info=dict(ground=True,poly=u[order].round(3).tolist(),rpoly=v[order].round(3).tolist(),
        corners=Q.tolist(),lengths=dims.tolist(),axis=axis.tolist(),upright=1,
        alignment=float(abs(T["down"][1])),edges=flags,n=int(base["count"]),points=point_list(base,2080),
        f=cam.fx,optics=vars(cam),visible=True,side=panel[0] if panel else None,
        extra=panel[1:] if panel and panel[0]["back"] else [],coverage=float(base["coverage"]),
        ratio=float(dims[0]/dims[1]),clipped=False,res=round(base['res'],3),
        span=(np.linalg.norm(np.roll(u[order],-1,axis=0)-u[order],axis=1).reshape(2,2).mean(0)).round(1).tolist(),
        center=u[order].mean(0).round(1).tolist(),disp=float(np.median(base["samples"][:,2])),
        static=bool(data.get("static",{}).get("converged",False)),
        desk_spread=float(T['spread']),projection_center=V.mean(0).tolist())
    return info,"supported" if panel and panel[0]['back'] else "limited"

def detect(g,left,right,cam=sup.NOMINAL,full=None):
    data=table.estimate(g,left,right,cam=cam,full=full)
    if full is not None and "pose" in data:
        diag=data.get("static",{})
        if not (diag.get("accepted") and diag.get("converged")):
            # Solver steps may improve the numerical cost without giving a
            # stable pose. Do not publish that result under a fast-fit label.
            # Rebuild the unmodified live estimate from this exact same pair.
            data=table.estimate(g,left,right,cam=cam)
    if "pose" not in data:return None,data["reason"]
    return geometry(g,(left,right),data,cam)
