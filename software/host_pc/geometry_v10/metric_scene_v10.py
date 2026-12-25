"""Calibrated OSC9 geometry on one validated, paired frame.

The caller must bind a physical calibration and a matching FPGA program
receipt before constructing a live input. This module has no viewer, socket,
image loader or synthetic fallback. It never infers dense depth from luma.
"""
import numpy as np
import cv2
import zlib,hashlib,json
from . import desk_strip_v10,workcell_v10
from udp_contest_v9 import reliable,DTYPE,CLOCK,Profile
from contest_geometry_v9 import at_pixel
from .box_support_v10 import Lens
from . import grounded_box_v10 as box
from . import optical_panel as display

def require(ok,label):
    if not ok:raise ValueError(label)

def sectors(q,conf,p):
    valid=reliable(q,conf)
    need=p["FB_MM_Q4"]
    lo=(need+1199)//1200
    hi=(need+599)//600
    levels=[]
    for index in range(5):
        u=slice(index*128,(index+1)*128)
        m=valid[:,u]
        codes=q[:,u]
        levels.append(2 if np.count_nonzero(m&(codes>=hi))>=24 else
                      1 if np.count_nonzero(m&(codes>=lo))>=24 else 0)
    severity=max(levels)
    if np.count_nonzero(valid)<4096 and severity!=2:severity=3
    return severity,levels

def proposal(q,p):
    # Reproduce FPGA's *proposal*, including floor division and sign. A box
    # fit must independently separate the object from any connected desk.
    mask=((q>=64)&(q<=6080)).astype('u1')
    count,ids,stats,centers=cv2.connectedComponentsWithStatsWithAlgorithm(mask,4,cv2.CV_32S,cv2.CCL_WU)
    if count<=1 or stats[1:,4].max()<16:return None
    k=int(np.argmax(stats[1:,4]))+1
    x,y,w,h,n=map(int,stats[k])
    u,v=[int(round(t*n))//n for t in centers[k]]
    total=int(q[ids==k].sum(dtype=np.uint64))
    z=(int(p['FB_MM_Q4'])*n)//total
    def divide(d,f):return (1 if d>=0 else -1)*((abs(d)*z)//int(f))
    return dict(x0=x,y0=y,x1=x+w-1,y1=y+h-1,
        x_mm=divide(u-int(p['CX_INT']),p['FX_INT']),
        y_mm=divide(v-int(p['CY_INT']),p['FY_INT']),z_mm=z)

class FrameGeometry:
    def __init__(self,profile):
        c=profile["camera"]
        p=profile["params"]
        code=profile["wire_id"]
        locator=profile.get("locator","all")
        require(locator in ("all","strip_v10","workcell_v10"),"unknown locator")
        self.cell=locator=="workcell_v10"
        self.strip=self.cell or locator=="strip_v10"
        epoch=92 if self.cell else 91 if self.strip else 90
        if self.strip:
            receipt=profile["locator_sources"]
            sha=hashlib.sha256(json.dumps([locator,epoch,profile["profile_sha256"],receipt],
                                           sort_keys=True).encode()).hexdigest()
            keys={"desk_strip_v10.v","strip_overlay_v10.py"}
            if self.cell:keys.update(("workcell_v10.v","workcell_overlay_v10.py"))
            require(set(receipt)==keys and
                    sha==profile["locator_sha256"] and int(sha[:8],16)==code,"locator identity")
        require(profile["mode"]=="physical" and code not in (0,0x09000001,0xfade0001) and
                code==c["calib_id"]==profile["internal_id"] and c["cfg_epoch"]==profile["epoch"]==epoch and
                (p["IMG_W"],p["IMG_H"],p["DMAX"],p["FRAC"])==(640,480,96,6) and
                (c["width"],c["height"],c["frac"])==(640,480,6) and c["rectified"] is True and
                27.5<=c["baseline_mm"]<=33. and abs(c["d_cx"])<1.e-5 and
                all(int(np.rint(c[k]))==p[k.upper()+"_INT"] for k in ("fx","fy","cx","cy")) and
                int(np.rint(64*c["fx"]*c["baseline_mm"]))==p["FB_MM_Q4"],"camera_profile")
        self.wire=Profile(epoch=epoch,calib_id=code,swap=profile["swap"])
        self.lens=Lens(c["fx"],c["fy"],c["cx"],c["cy"],c["d_cx"])
        self.cam=dict(c);self.p=dict(p)
    def identity(self,f):
        require((f["width"],f["height"],f["cfg_epoch"],f["calib_id"],f["flags"],f["frac"])==
                (640,480,self.wire.epoch,self.wire.calib_id,self.wire.flags|1,6),"wrong camera or epoch")
        blob=f["raw"]
        require(type(blob) is bytes and len(blob)==640*480*7 and zlib.crc32(blob)==f["crc32"],"invalid raw frame")
        view=np.frombuffer(blob,DTYPE).reshape(480,640)
        for key in DTYPE.names:
            actual=f[key];ref=view[key]
            require(actual.dtype==ref.dtype and actual.shape==ref.shape and
                    actual.ctypes.data==ref.ctypes.data and actual.strides==ref.strides and
                    not actual.flags.writeable,"detached plane")
    def check(self,f):
        self.identity(f)
        cert=f["certificate"]
        severity,s=sectors(f["disp_q"],f["conf"],self.p)
        require(cert["sectors"]==s and cert["global_alert"]==severity,"sector report")
        require(0<cert["alert_ticks"]<=CLOCK//20,"alert_late")
        require(cert["loc_ok"] and not cert["loc_error"],"locator error")
        q=f["disp_q"]
        if self.strip:
            active,_=desk_strip_v10.foreground(q,f["conf"])
            q=np.where(active,q,np.uint16(0))
        if self.cell:q,_=workcell_v10.admitted(q)
        actual=proposal(q,self.p)
        require(cert['found']==(actual is not None),"proposal presence")
        xyz=("x0","y0","x1","y1","x_mm","y_mm","z_mm")
        require(all(cert[k]==(actual[k] if actual else 0) for k in xyz),"proposal geometry")
        return dict(frame_id=f["frame_id"],tick=str(cert["tick"]),crc32=f["crc32"],
                    sectors=s,global_alert=severity,proposal=actual,alert_ms=cert["alert_ticks"]*1000./CLOCK)
    def sample(self,f,u,v):
        self.identity(f)
        require(type(u) is int and type(v) is int,"integer pixel required")
        return at_pixel(f,u,v,self.cam)
    def inspect(self,f):
        meta=self.check(f)
        if self.cell and meta["proposal"] is None:
            return dict(meta,reason="no_interior_component",box=None)
        l,r,q,c=[np.ascontiguousarray(f[k]) for k in ('left','right','disp_q','conf')]
        low,dim,glare,*_=display.check_signal(f["raw_left"],f["raw_right"],False)
        if dim:return dict(meta,reason="dim",box=None)
        mask=display.cells.select(display.cells.observe(l,r,q,c))
        require(not np.any(mask&~reliable(q,c)),"untrusted depth")
        grid=np.where(mask[::3,::3],q[::3,::3],np.uint16(0))
        pair=[cv2.resize(display.render_eye(im,True,low),(320,240),interpolation=cv2.INTER_AREA) for im in (l,r)]
        face,why=box.detect(grid,*pair,cam=self.lens,full=(l,r,q,c))
        if not face:return dict(meta,reason=why,box=None)
        if not face.get("static"):return dict(meta,reason="fit_not_confirmed",box=None)
        if not (face.get("ground") and not face["clipped"] and face["side"] and face["side"]["back"]):
            return dict(meta,reason="rear_not_confirmed",box=None)
        result=self.measure(face,grid)
        if self.cell:
            v=np.asarray(result["corners_mm"])/self.cam["baseline_mm"]
            if not workcell_v10.agrees(box.project(v,self.lens,0),meta["proposal"]):
                return dict(meta,reason="component_disagrees",box=None)
        return dict(meta,reason="optical_fit",box=result,glare=glare)
    def measure(self,f,g):
        require(f.get("static") and f.get("ground") and not f["clipped"] and f["upright"]==1 and
                f["side"] and f["side"]["back"] and f['optics']==vars(self.lens),"incomplete fit")
        for s in [f,f["side"],*f["extra"]]:
            pts=np.asarray(s["points"])
            require(pts.ndim==2 and pts.shape[1]==3 and len(pts)>=20 and pts.dtype.kind in "iu",
                    "missing witness")
            x,y,q=pts.T
            require(np.all((x%3==0)&(y%3==0)&(x>=0)&(x<640)&(y>=0)&(y<480)&(q>0)&(q<6144))
                 and np.array_equal(g[y//3,x//3],q),"mixed depth samples")
        native=np.asarray(f["corners"],float)
        axis=np.asarray(f["axis"],float)
        thickness=float(f["side"]["distance"])
        require(native.shape==(4,3) and axis.shape==(3,) and np.isfinite(native).all() and
              abs(np.linalg.norm(axis)-1.)<1.e-6 and 0.<thickness<1.e4,"invalid geometry")
        v=np.concatenate([native,native+axis*thickness])
        a,b=native[1]-native[0],native[3]-native[0]
        M=np.stack((a,b,axis))
        dims=np.linalg.norm(M,axis=1)
        require(min(dims)>0 and np.allclose(M@M.T,np.diag(dims**2),rtol=1.e-6,atol=1.e-6) and
             np.allclose(native[2],native[0]+a+b) and np.allclose(dims[:2],f['lengths']) and
             np.allclose(v.mean(0),f["projection_center"]) and np.min(v[:,2])>0,"nonrigid")
        for eye,name in enumerate(("poly","rpoly")):
            p=box.project(v,self.lens,eye)
            require(np.all((p>=0)&(p<[640,480])) and np.max(abs(p[:4]-np.asarray(f[name])))<.001,
                "outside stereo support")
        scale=float(self.cam["baseline_mm"])
        L,W=sorted((float(dims[0]*scale),thickness*scale),reverse=True)
        H=float(dims[1]*scale)
        return dict(L_mm=L,W_mm=W,H_mm=H,V_mm3=L*W*H,center_mm=(v.mean(0)*scale).tolist(),
              corners_mm=(v*scale).tolist(),observed_panels=2+len(f["extra"]),
              measured_surface_points=sum(len(s['points']) for s in (f,f["side"],*f["extra"])),
              hidden_faces_inferred=True,accuracy_verified=False)
