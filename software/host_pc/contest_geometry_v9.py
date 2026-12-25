"""Read-only geometry on matched FPGA Q6 and an audited rectified camera."""
import math,time
import numpy as np
from udp_contest_v9 import reliable,CLOCK
from contest_record_v9 import sample_id


def camera_ok(cam):
    if not cam:raise ValueError("optical_profile_required")
    f=np.array([cam[k] for k in ("fx","fy","baseline_mm","cx","cy","d_cx")])
    if not np.isfinite(f).all() or min(f[:3])<=0:raise ValueError("bad_intrinsics")


def at_pixel(frame,x,y,cam):
    """Left rectified raster only. No interpolation, neighbourhood or hole fill."""
    if not 0<=x<frame["width"] or not 0<=y<frame["height"]:
        raise ValueError("outside_depth_image")
    code=int(frame["disp_q"][y,x])
    conf=int(frame["conf"][y,x])
    out=dict(id=int(frame["frame_id"]),u=int(x),v=int(y),q6=code,conf=conf)
    if not 0<code<6144:return dict(out,reason="invalid")
    d=code/64.
    out["d_px"]=d
    if conf&0x12!=2:return dict(out,reason="untrusted")
    if not frame["calib_id"] or cam is None:return dict(out,reason="uncalibrated")
    camera_ok(cam)
    divisor=d-float(cam["d_cx"])
    if divisor<=0:return dict(out,reason="infinite")
    z=float(cam["fx"])*float(cam["baseline_mm"])/divisor
    a=(x-cam["cx"])*z/cam["fx"]
    b=(y-cam["cy"])*z/cam["fy"]
    return dict(out,x_mm=float(a),y_mm=float(b),z_mm=z,range_mm=math.sqrt(a*a+b*b+z*z))


def location(frame):
    """Fast FPGA connected-component proposal. Never substitute for a box fit."""
    c=frame["certificate"]
    if not frame["calib_id"] or not c["loc_ok"] or not c["found"] or c["loc_error"]:
        return None
    return dict(u=(c["x0"]+c["x1"])/2,v=(c["y0"]+c["y1"])/2,
                box=[c[k] for k in ("x0","y0","x1","y1")],
                xyz_mm=[c[k] for k in ("x_mm","y_mm","z_mm")],
                t_ms=c["location_ms"],id=frame["frame_id"])


def measured_points(frame,cam,step=2):
    if not frame["calib_id"]:raise ValueError("uncalibrated")
    camera_ok(cam)
    if not isinstance(step,int) or step<1:raise ValueError("sampling")
    q=frame["disp_q"][::step,::step]
    conf=frame["conf"][::step,::step]
    d=q.astype("f")/64.-float(cam["d_cx"])
    good=reliable(q,conf)&(d>0)
    z=float(cam["fx"]*cam["baseline_mm"])/np.maximum(d,.001)
    # Viewing clip only. Raw point readout does not use this depth range.
    y,x=np.nonzero(good&(z>=120)&(z<=4500))
    depth=z[y,x]
    x=(x*step).astype("i")
    y=(y*step).astype("i")
    xyz=np.empty((len(x),3),dtype="f")
    xyz[:,0]=(x-float(cam["cx"]))*depth/float(cam["fx"])
    xyz[:,1]=(y-float(cam["cy"]))*depth/float(cam["fy"])
    xyz[:,2]=depth
    return xyz,frame["left"][y,x],frame["disp_q"][y,x]


def box_pose(summary,cam):
    """Camera coordinates from the two fitted in-plane coordinates and height."""
    from silhouette_v71 import project,VERTICES,rot
    n=np.asarray(summary["plane_n"],dtype=float)
    if n.shape!=(3,) or not np.isfinite(n).all() or abs(np.linalg.norm(n)-1)>.0001:
        raise ValueError("plane_normal")
    ex=np.cross(n,[1.,0.,0.])
    if np.linalg.norm(ex)<1.e-5:raise ValueError("plane_degenerate")
    ex/=np.linalg.norm(ex)
    basis=np.column_stack((ex,np.cross(n,ex)))
    offset=float(summary["plane_d"])
    bits=np.r_[summary["center_table_mm"],summary["yaw_rad"],summary["dims_xy_mm"],summary["H_mm"]]
    if bits.shape!=(6,) or not np.isfinite(bits).all() or min(bits[3:])<=0:
        raise ValueError("invalid_cuboid")
    # Preserve the solver's XY order. Sorting XY here would rotate a thin box by 90 degrees.
    if not np.allclose(sorted(bits[3:5]),sorted((summary["L_mm"],summary["W_mm"])),rtol=1e-6):
        raise ValueError("inconsistent_cuboid")
    coeff=tuple(cam[k] for k in ("fx","fy","cx","cy","baseline_mm","d_cx"))
    xyz=basis@bits[:2]+n*(bits[-1]/2-offset)
    if not np.isfinite(xyz).all() or xyz[2]<=0:raise ValueError("center_behind_camera")
    uv=xyz[:2]/xyz[2]*np.array(coeff[:2])+np.array(coeff[2:4])
    corners=project(bits,n,offset,basis,coeff,0)
    axes=np.column_stack((basis@rot(bits[2]),n))
    vertices=xyz+((VERTICES-[0.,0.,.5])*bits[3:])@axes.T
    reproj=vertices[:,:2]/vertices[:,2:]*coeff[:2]+coeff[2:4]
    if not np.allclose(reproj,corners,rtol=0.,atol=1e-6):
        raise ValueError("cuboid_projection")
    return dict(xyz_mm=xyz.tolist(),image_center=uv.tolist(),range_mm=float(np.linalg.norm(xyz)),
                corners_px=corners.tolist(),corners_xyz_mm=vertices.tolist())


def bound_model(f,r):
    """A fit belongs to the last original raster of its own 1/8-frame burst."""
    if not f or not f["calib_id"] or not r or r.get("superseded") or "reason" in r:return False
    keys=r.get("frame_keys",())
    if not keys or len(keys)!=r.get("n") or len(keys) not in (1,8):return False
    return (tuple(keys[-1])==sample_id(f) and
            (r["last"],r["tick"],r["calib_id"])==(f["frame_id"],f["certificate"]["tick"],f["calib_id"]) and
            len(r.get("corners_xyz_mm",()))==8 and len(r.get("dimensions_mm",()))==3)


def measure(frames,lock,*,numeric="reference"):
    """Never infer depth from images. Do not reuse a result on a later frame."""
    from temporal_v7 import fuse_depth,measurement_gate
    from metrology_v9 import measure_box_v9
    if lock is None or not lock.profile.calib_id:raise ValueError("uncalibrated")
    if numeric not in ("reference","cached"):raise ValueError("offline_only_kernel")
    lock.check()
    start=time.perf_counter()
    if len(frames) not in (1,8):raise ValueError("burst_length")
    for i,f in enumerate(frames):
        p=lock.profile
        if (f["calib_id"],f["cfg_epoch"],f["width"],f["height"],f["flags"],f["frac"])!=(
            p.calib_id,p.epoch,640,480,p.flags|1,6):
            raise ValueError("wrong_profile")
        c=f["certificate"]
        if abs(c["dt_cyc"])>min(c["line_l"],c["line_r"]):raise ValueError("out_of_sync")
        if i:
            prev=frames[i-1]
            interval=(c["tick"]-prev["certificate"]["tick"])&0xffffffffffffffff
            if (prev["generation"]!=f["generation"] or (f["frame_id"]-prev["frame_id"])&0xffffffff!=1
                or not 0<interval<.090*CLOCK or not 0<f["seconds"]-prev["seconds"]<.090):
                raise ValueError("frame_gap")
    out=dict(source="OSC9",numeric=numeric,calib_id=f["calib_id"],first=frames[0]["frame_id"],last=f["frame_id"],
             n=len(frames),tick=c["tick"],fingerprints=[a["crc32"] for a in frames],
             frame_keys=[sample_id(a) for a in frames],field_verified=False)
    try:
        left,right=f["left"],f["right"]
        q,conf=f["disp_q"],f["conf"]
        # Only trusted non-filled FPGA samples enter either route.
        if len(frames)==8:
            views=np.asarray([(a["left"],a["right"]) for a in frames])
            samples=np.stack([np.where(reliable(a["disp_q"],a["conf"]),a["disp_q"],65535).astype("<u2")
                              for a in frames])
            (left,right),motion,q=fuse_depth(views,samples,return_pair=True)
            conf=np.where(q==65535,0,conf).astype("u1")
            out["motion"]=motion
        else:
            q=np.where(reliable(q,conf),q,65535).astype("<u2")
        fitted=measure_box_v9(left,right,q,conf_u8=conf,numeric=numeric,**lock.cam)
        gate=measurement_gate(fitted,q.shape)
        if not gate.get("valid") or not fitted.get("publishable"):
            out["reason"]=gate.get("reject_reason") or "solver_veto"
        else:
            dims=[float(fitted[k]) for k in ("L_mm","W_mm","H_mm")]
            if not np.isfinite(dims).all() or min(dims)<=0:raise ValueError("invalid_dimensions")
            pose=box_pose(fitted,lock.cam)
            out.update(dimensions_mm=dims,volume_cm3=math.prod(dims)/1000.,**pose)
    except (ValueError,FloatingPointError,np.linalg.LinAlgError) as exc:
        out["reason"]=str(exc) or type(exc).__name__
    lock.check()
    out["solver_ms"]=(time.perf_counter()-start)*1000
    return out
