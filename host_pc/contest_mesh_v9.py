"""Model-conditioned selection of measured surface samples. Never create a new disparity.

All mesh vertices retain the native pixel, code and confidence from the final
raster. Faces connect adjacent supported pixels only. An inferred closed box is
exported separately and intentionally carries no depth samples.
"""
import numpy as np
from contest_geometry_v9 import camera_ok,bound_model
from udp_contest_v9 import reliable

VERTEX=np.dtype([("xyz","<f4",(3,)),("gray","u1"),("q","<u2"),("conf","u1"),
                 ("u","<u2"),("v","<u2"),("side","u1")])
FACE=np.dtype([("n","u1"),("indices","<i4",(3,))])


def basis(model):
    p=np.asarray(model["corners_xyz_mm"],float)
    if p.shape!=(8,3) or not np.isfinite(p).all() or np.min(p[:,2])<=0:raise ValueError("mesh_corners")
    spans=p[[4,2,1]]-p[0]
    sizes=np.linalg.norm(spans,axis=1)
    if min(sizes)<=0 or not np.allclose(np.r_[np.sort(sizes[:2])[::-1],sizes[2]],
                                        model["dimensions_mm"],rtol=1.e-6,atol=1.e-5):
        raise ValueError("mesh_extents")
    axes=spans/sizes[:,None]
    weights=(np.arange(8)[:,None]&[4,2,1])!=0
    if (not np.allclose(axes@axes.T,np.eye(3),rtol=0,atol=1.e-6) or
        not np.allclose(p,p[0]+weights@spans,atol=1.e-5,rtol=1.e-7)):
        raise ValueError("mesh_basis")
    return p,axes,sizes


def solid(model):
    """A separate fitted solid for CAD. Orient each quad outward."""
    p,_,_=basis(model)
    mid=p.mean(0)
    lines=["# Parametric fit only. Hidden faces are inferred, not depth observations.",
           "# Millimetres. Rectified left camera coordinates. +X right, +Y down, +Z forward.",
           f"# Frame {model['last']}, samples {model['n']}, calibration {model['calib_id']:08x}",
           "o inferred_cuboid"]
    lines.extend("v "+" ".join(f"{v:.10f}" for v in point) for point in p)
    for bit,a,b in ((1,2,4),(2,4,1),(4,1,2)):
        for low in (0,bit):
            ids=[low,low|a,low|a|b,low|b]
            u,v,w,_=p[ids]
            if np.cross(v-u,w-u)@(u-mid)<0:ids.reverse()
            lines.append("f "+" ".join(str(i+1) for i in ids))
    return ("\n".join(lines)+"\n").encode("ascii")


def triangles(v,h,w,fx,fy,fb):
    if len(v)<4:return np.empty((0,3),dtype="<i4")
    grid=np.full((h,w),-1,"i")
    grid[v["v"],v["u"]]=np.arange(len(v),dtype="i")
    corners=np.stack((grid[:-1,:-1],grid[:-1,1:],grid[1:,:-1],grid[1:,1:]),axis=-1)
    # Never bridge a hole, a face boundary or a discontinuity.
    ids=corners[np.all(corners>=0,axis=2)]
    ids=ids[np.all(v["side"][ids]==v["side"][ids[:,0],None],axis=1)]
    if not len(ids):return np.empty((0,3),dtype="<i4")
    z=v["xyz"][ids,2].astype(float)
    mid=z.mean(axis=1)
    reach=6.*mid/min(fx,fy)+mid**2/(64*fb)
    keep=np.ptp(z,axis=1)<=reach
    ids,z=ids[keep],z[keep]
    # Shorter diagonal, oriented toward the observing camera.
    main=np.abs(z[:,0]-z[:,3])<=np.abs(z[:,1]-z[:,2])
    return np.where(main[:,None],ids[:,[0,2,3,0,3,1]],ids[:,[0,2,1,1,2,3]]).reshape(-1,3)


def visible(frame,model,cam):
    """Intersect camera rays with the fitted hull to SELECT original samples.
    Depth itself is always fx*B/(Q6/64-d_cx). No interpolation or mesh infill.
    """
    if not bound_model(frame,model):raise ValueError("mesh_source")
    camera_ok(cam)
    q=frame["disp_q"]
    c=frame["conf"]
    gray=frame["left"]
    if (q.shape!=(frame["height"],frame["width"]) or q.shape!=c.shape or q.shape!=gray.shape or
        q.dtype!=np.uint16 or c.dtype!=np.uint8 or gray.dtype!=np.uint8 or frame.get("frac",6)!=6):
        raise ValueError("mesh_raster")
    return _select_samples(q,c,gray,model,cam)


def _select_samples(q,c,gray,model,cam):
    """Pure projection for a bound frame or an independently checked optical fixture."""
    p,axes,sizes=basis(model)
    fx,fy,cx,cy,B,dcx=(float(cam[k]) for k in ("fx","fy","cx","cy","baseline_mm","d_cx"))
    fb=fx*B
    uv=p[:,:2]/p[:,2:]*[fx,fy]+[cx,cy]
    if not np.allclose(uv,model["corners_px"],rtol=0.,atol=1.e-6):raise ValueError("mesh_camera")
    h,w=q.shape
    x0,y0=np.maximum(0,np.floor(uv.min(0)-18).astype(int))
    x1,y1=np.minimum([w,h],np.ceil(uv.max(0)+19).astype(int))
    if x0>=x1 or y0>=y1:raise ValueError("mesh_out_of_view")
    roi=np.s_[y0:y1,x0:x1]
    y,x=np.nonzero(reliable(q[roi],c[roi]))
    y+=y0
    x+=x0
    ray=np.stack(((x-cx)/fx,(y-cy)/fy,np.ones(len(x))),axis=1)
    origin=-axes@p[0]
    if origin[2]<=0:raise ValueError("mesh_camera_below_desk")
    direction=ray@axes.T
    parallel=np.abs(direction)<1.e-12
    denom=np.where(parallel,1.,direction)
    lo,hi=-origin/denom,(sizes-origin)/denom
    front=np.where(parallel,-np.inf,np.minimum(lo,hi))
    back=np.where(parallel,np.inf,np.maximum(lo,hi))
    near=np.max(front,axis=1)
    inside=~np.any(parallel&((origin<0)|(origin>sizes)),axis=1)
    hit=inside&(near>0)&(np.min(back,axis=1)>=near)
    axis=np.argmax(front,axis=1)
    side=axis*2+(direction[np.arange(len(x)),axis]<0)
    d=q[y,x].astype("f")/64.-dcx
    z=fb/np.maximum(d,.001)
    valid=(d>0)&(z>=120)&(z<=4500)
    desk=-direction[:,2]*(fb/origin[2])
    delta=d-desk
    outside=(x<np.floor(uv[:,0].min())-5)|(x>np.ceil(uv[:,0].max())+5)|(
             y<np.floor(uv[:,1].min())-5)|(y>np.ceil(uv[:,1].max())+5)
    table=outside&valid&(desk>.25)&(abs(delta)<.35)
    count=int(table.sum())
    noise=None
    keep=np.zeros(len(x),bool)
    if count>=48:
        err=delta[table]
        bias=float(np.median(err))
        noise=float(np.clip(1.4826*np.median(abs(err-bias)),1./64.,.12))
        pred=np.divide(fb,near,out=np.zeros_like(near),where=hit)
        # Ambiguous or coplanar table samples are deliberately absent.
        keep=valid&hit&(side!=4)&(delta-bias>2.5*noise)&(abs(d-pred)<3.5*noise)
    v=np.empty(int(keep.sum()),VERTEX)
    x,y,z=x[keep],y[keep],z[keep]
    v["u"],v["v"],v["q"],v["conf"],v["gray"],v["side"]=x,y,q[y,x],c[y,x],gray[y,x],side[keep]
    v["xyz"][:,0]=(x-cx)*z/fx
    v["xyz"][:,1]=(y-cy)*z/fy
    v["xyz"][:,2]=z
    faces=triangles(v,h,w,fx,fy,fb)
    stats=dict(vertices=len(v),triangles=len(faces),pixel_hits=int(hit.sum()),desk_samples=count,desk_sigma_px=noise,
               face_samples=np.bincount(v["side"],minlength=6).tolist(),
               state="mesh" if len(faces) else "points_only" if len(v) else "insufficient_surface_evidence")
    return v,faces,stats


def product(frame,model,cam):
    v,ids,stats=visible(frame,model,cam)
    return _encode(v,ids,stats)


def _encode(v,ids,stats):
    h=("ply\nformat binary_little_endian 1.0\n"
       "comment Unit mm. Original final-frame Q6 samples selected by fitted geometry.\n"
       "comment Neighbour triangles only. No hidden faces or filled depths.\n"
       f"element vertex {len(v)}\nproperty float x\nproperty float y\nproperty float z\n"
       "property uchar intensity\nproperty ushort disparity_q6\nproperty uchar confidence\n"
       "property ushort pixel_u\nproperty ushort pixel_v\nproperty uchar surface_id\n"
       f"element face {len(ids)}\nproperty list uchar int vertex_indices\nend_header\n")
    faces=np.empty(len(ids),FACE)
    faces["n"]=3
    faces["indices"]=ids
    return h.encode("ascii")+v.tobytes()+faces.tobytes(),stats
