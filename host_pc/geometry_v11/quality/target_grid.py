"""Online consistency checks for a physical 9 by 6 inner-corner calibration grid.

The pitch and pattern exist only in this instrument. The pinhole pose uses
the left eye alone. Disparities, right-eye pixels and triangulated spans are
independent measurements. No object solver, calibration map or receiver is
modified. All coordinates are millimetres in the rectified left-camera frame.
"""
from dataclasses import dataclass
import numpy as np
import cv2
from udp_contest_v9 import reliable
from .. import panels
from ..panels import need
from . import optical_range

XY=np.mgrid[:9,:6].T.reshape(-1,2).astype(float)
INDICES=np.array([0,8,53,45])
PITCHES=(18,24)
MIN_POSES=12
MAX_POSES=28


def board(pitch):
    need(type(pitch) is int and pitch in PITCHES,"grid_pitch")
    return np.c_[XY*pitch,np.zeros(54)]


def canonical(points):
    v=np.asarray(points,float)
    need(v.shape==(54,2) and np.isfinite(v).all(),"grid_points")
    g=v.reshape(6,9,2)
    if g[0,-1,0]<g[0,0,0]:g=g[::-1,::-1]
    dx,dy=np.diff(g,axis=1),np.diff(g,axis=0)
    # Require a landscape board. No left/right reflection based on which
    # hypothesis would give a nicer disparity or better depth agreement.
    need(dx[...,0].min()>2. and dy[...,1].min()>2.,"grid_landscape")
    need(min(np.linalg.norm(dx,axis=2).min(),np.linalg.norm(dy,axis=2).min())>5.,
         "grid_too_small")
    pts=np.ascontiguousarray(g.reshape(-1,2))
    need(np.all((pts>4.)&(pts<[635.,475.])),"grid_cropped")
    return pts


def detect(image,kind):
    im=np.ascontiguousarray(image)
    need(im.shape==(480,640) and im.dtype==np.uint8,"grid_pixels")
    ok,pts=cv2.findChessboardCornersSB(im,(9,6),
            flags=cv2.CALIB_CB_NORMALIZE_IMAGE|cv2.CALIB_CB_ACCURACY)
    need(ok,"grid_missing_"+kind)
    return canonical(pts.reshape(-1,2))


def find(image,names):
    return np.stack([detect(image[key],key) for key in names])


def span(cloud):
    """Length of the mean edge vector, with identical treatment of both models."""
    table=cloud.reshape(6,9,3)
    return np.array([np.linalg.norm((table[:,-1]-table[:,0]).mean(0)),
                     np.linalg.norm((table[-1]-table[0]).mean(0))])


def check_corners(points,cam,pitch):
    """Use the physical target to predict the depth of each left optical ray."""
    target=board(pitch)
    need(np.shape(points)==(2,54,2),"grid_count")
    a,b=(canonical(p) for p in points)
    f,g,B,dc=(float(cam[k]) for k in ("fx","fy","baseline_mm","d_cx"))
    k=np.array([[f,0.,cam["cx"]],[0.,g,cam["cy"]],[0.,0.,1.]])
    need(min(f,g,B)>0. and np.isfinite(k).all(),"grid_camera")
    obs=a[:,0]-b[:,0]-dc
    need(np.min(obs)>1.,"grid_order")
    ok,r,t=cv2.solvePnP(target,a,k,None,flags=cv2.SOLVEPNP_ITERATIVE)
    need(ok,"grid_pose")
    rotation=cv2.Rodrigues(r)[0]
    world=target@rotation.T+t.ravel()
    need(world[:,2].min()>0.,"grid_behind")
    left=panels.project(world,cam)
    residuals=np.linalg.norm(left-a,axis=1)
    rms=float(np.sqrt(np.mean(residuals**2)))
    need(np.isfinite(rms) and rms<1.2,"grid_planarity")
    disparity=f*B/world[:,2]
    # A pose from the printed pitch only predicts disparity. To measure
    # spans, use the actual detected disparities without using the pitch.
    stereo=panels.rays(a,cam)*(f*B/obs)[:,None]
    xlength,ylength=span(stereo)
    normal=rotation[:,2]
    if normal@world.mean(0)>0.:normal=-normal
    delta=a[:,1]-b[:,1]
    ref=np.array([8.,5.])*pitch
    err=np.array([xlength,ylength])/ref-1.
    result=dict(points=54,pitch_mm=pitch,mono_reprojection_rms_px=rms,
                mono_z_mm=float(np.median(world[:,2])),
                stereo_z_mm=float(np.median(stereo[:,2])),
                measured_mm=[float(xlength),float(ylength)],nominal_mm=ref.tolist(),
                span_error_pct=(100.*err).tolist(),
                expected_minus_observed_px=float(np.median(disparity-obs)),
                residual_grid_px=delta.reshape(6,9).tolist(),
                row_abs_px=np.percentile(abs(delta),[50,95,100]).tolist(),
                center_px=a.mean(0).tolist(),normal=normal.tolist(),
                corners=a[INDICES].tolist(),corner_disparity_px=float(np.median(obs)))
    return result,normal,float(normal@world.mean(0))


def native_error(frame,cam,points,normal,distance):
    """No disparity interpolation or inlier-based tail removal."""
    mask=np.zeros((480,640),"u1")
    cv2.fillConvexPoly(mask,np.rint(points[0,INDICES]*32).astype("i"),1,shift=5)
    # The checkerboard has a full outer ring beyond the inner corners.
    y,x=np.nonzero(mask)
    rays=panels.rays(np.c_[x,y],cam)
    z=distance/(rays@normal)
    need(len(z)>100 and np.isfinite(z).all() and z.min()>0.,"grid_rays")
    fB=cam["fx"]*cam["baseline_mm"]
    expected=fB/z+cam["d_cx"]
    ok=(expected>=2.)&(expected<96.)
    q,f=frame["disp_q"][y,x],frame["conf"][y,x]
    keep=ok&reliable(q,f)
    info=dict(inside=len(x),in_range=int(ok.sum()),valid=int(keep.sum()),
              valid_pct=100.*float(keep.sum()/max(1,ok.sum())))
    if keep.sum()>=100:
        actual=q[keep].astype(float)/64.
        e=actual-expected[keep]
        need((actual>cam["d_cx"]).all(),"grid_parallax")
        relative=fB/(actual-cam["d_cx"])/z[keep]-1.
        info.update(abs_px=np.percentile(abs(e),[50,95]).tolist(),
                    offset_px=float(np.median(e)),
                    over_one_pct=100.*float(np.mean(abs(e)>1.)),
                    z_abs_pct=np.percentile(100.*abs(relative),[50,95]).tolist())
    return info


@dataclass(frozen=True)
class Observation:
    raw: np.ndarray
    report: dict


def observe(frames,cam,pitch):
    """Only numerical corners and a summary leave the frame scope."""
    need(len(frames)==8,"grid_frames")
    board(pitch)
    current=frames[-1]
    rect=("left","right")
    right_now=find(current,rect)
    before=find(frames[0],rect)
    motion=np.linalg.norm(right_now-before,axis=-1)
    need(np.percentile(motion,95)<.8,"grid_moved")
    raw=find(current,("raw_left","raw_right"))
    out,n,distance=check_corners(right_now,cam,pitch)
    out.update(native=native_error(current,cam,right_now,n,distance),
               travel_px=float(np.percentile(motion,95)),
               raw_abs_px=np.percentile(abs(raw[0,:,1]-raw[1,:,1]),[50,95]).tolist())
    # A failed consistency check is still a real observation. Never drop
    # a pose merely because its measured depth differs from expectation.
    return Observation(raw,out)


def coverage(samples):
    """Spatial and angular diversity. Never rank a view by its fitted error."""
    if not samples:
        return dict(count=0,cells=[0]*9,turn_deg=0.,zones=0,sufficient=False)
    centers=np.array([item.report["center_px"] for item in samples])
    half=np.array([item.report["normal"] for item in samples])
    keys=(np.digitize(centers[:,0],(240,400))+
          3*np.digitize(centers[:,1],(180,300)))
    counts=np.bincount(keys,minlength=9)
    turn=np.degrees(np.arccos(np.clip((half@half.T).min(),-1.,1.)))
    zones=np.count_nonzero(counts)
    occupied=counts.reshape(3,3)>0
    enough=bool(occupied[[0,2]].any(1).all() and occupied[:,[0,2]].any(0).all())
    return dict(count=len(samples),cells=counts.tolist(),turn_deg=float(turn),zones=int(zones),
                sufficient=bool(len(samples)>=MIN_POSES and zones>=4 and turn>=20. and enough))


def fresh(observation,samples):
    """A genuinely different view, including a check for repeated patterns."""
    a=observation.raw
    def shift(q):
        b=q.raw
        distance=np.sqrt(np.mean(np.sum((a-b)**2,axis=-1)))
        reflected=np.sqrt(np.mean(np.sum((a-b[:,::-1])**2,axis=-1)))
        return min(distance,reflected)
    need(all(shift(q)>=8. for q in samples),"grid_same_pose")


def validate_metric(pair,observed,pitch):
    target=board(pitch)
    dt=pair.check(observed,target,pitch)
    need(np.isfinite(dt).all(),"grid_unstable_fit")
    size=np.abs(dt[:,:2]).max(axis=1)
    return dict(observations=len(dt),span_p50_pct=float(np.median(size)),
                span_max_pct=float(size.max()),row_mae_px=float(np.mean(dt[:,5])),
                col_mae_px=float(np.mean(dt[:,4])))


def calibrate(samples,cam,pitch):
    """Run monocular plus joint calibration of raw coordinates in memory.

    Numerical plausibility is checked against the attached rig. A separately
    presented pose may compare this candidate but cannot modify it.
    """
    need(coverage(samples)["sufficient"],"grid_coverage")
    need(all(s.report["pitch_mm"]==pitch for s in samples),"grid_different_pitch")
    raw=np.stack([s.raw for s in samples])
    pair=optical_range.Pair.fit(raw,board(pitch))
    k=np.stack(pair.K)
    b=float(np.linalg.norm(pair.T))
    need(np.isfinite(k).all() and np.isfinite(pair.rms) and
         np.all((k[:,0,0]>250.)&(k[:,0,0]<1600.)&(k[:,1,1]>250.)&(k[:,1,1]<1600.))
         and np.all((k[:,:2,2]>0.)&(k[:,:2,2]<[640.,480.]))
         and abs(b/cam["baseline_mm"]-1.)<.10 and pair.T[0]<-.8*b and
         pair.rms<1.,"grid_unstable_fit")
    train=validate_metric(pair,raw,pitch)
    info=dict(rms_px=pair.rms,baseline_mm=b,fx=k[:,0,0].tolist(),fy=k[:,1,1].tolist(),
              fit=train,applied=False)
    return pair,info


def compare(pair,sample,pitch,cam):
    """Evaluate a new pose of the already-locked candidate on the raw rays."""
    need(sample.report["pitch_mm"]==pitch,"grid_different_pitch")
    cloud=pair.reconstruct(sample.raw)
    need(np.isfinite(cloud).all() and np.min(cloud[:,2])>0.,"grid_unstable_fit")
    measured=span(cloud)
    pct=100.*(measured/np.array(sample.report["nominal_mm"])-1.)
    stats=dict(measured_mm=measured.tolist(),span_error_pct=pct.tolist(),
               span_max_pct=float(np.max(abs(pct))),
               installed_span_max_pct=max(map(abs,sample.report["span_error_pct"])),
               installed_row_p95_px=sample.report["row_abs_px"][1])
    a,b=cv2.stereoRectify(*[p for eye in zip(pair.K,pair.D,strict=True) for p in eye],
                            (640,480),pair.R,pair.T,alpha=0.,flags=cv2.CALIB_ZERO_DISPARITY)[:2]
    norm=[]
    for k,d,r,x in zip(pair.K,pair.D,(a,b),sample.raw,strict=True):
        ray=cv2.undistortPointsIter(x.reshape(-1,1,2),k,d,r,None,(3,16,1.e-10)).reshape(54,2)
        norm.append(ray)
    # Compare angles using the installed effective vertical focal length.
    stats["row_p95_px"]=float(cam["fy"]*np.percentile(abs(norm[0][:,1]-norm[1][:,1]),95))
    need(np.isfinite(stats["row_p95_px"]),"grid_unstable_fit")
    return stats
