"""Estimate the rig pose above a flat, horizontal 9x6-corner target.

Numerical diagnostic only. Both rectified rays come directly from the FPGA.
No sampling of box sizes or automatic change to either rectification map.
"""
import argparse
from check_live_alignment import HTTPConnection,profile,corners,receive,cv2,np,require,json


def points(gray):
    base=corners(gray)
    if base is not None:return base
    # A shallow viewing angle foreshortens a grid aligned with the floor.
    tall=cv2.resize(gray,None,fx=1.,fy=2.,interpolation=cv2.INTER_CUBIC)
    fit=corners(tall)
    if fit is None:return None
    fit[:,1]=(fit[:,1]+.5)*.5-.5
    return fit


def estimate(eyes,cal,pitch):
    if any(eye is None for eye in eyes):return dict(status="NEED_BOTH_GRIDS")
    left,right=eyes
    p=np.asarray(cal["P1"],float)
    r=np.asarray(cal["P2"],float)
    require(left.shape==right.shape==(54,2),"target shape")
    require(np.isfinite(pitch) and pitch>0,"physical grid pitch required")
    dy=np.percentile(abs(left[:,1]-right[:,1]),95)
    if dy>.65 or np.min(left[:,0]-right[:,0])<=p[0,2]-r[0,2]:
        return dict(status="REVIEW_RECTIFICATION",p95_px=float(dy))
    q=cv2.triangulatePoints(p,r,left.T.copy(),right.T.copy())
    require(np.isfinite(q).all() and np.min(abs(q[3]))>1.e-8,"invalid rays")
    xyz=(q[:3]/q[3]).T
    center=xyz.mean(0)
    delta=xyz-center
    normal=np.linalg.svd(delta,full_matrices=False)[-1][-1]
    if normal@center<0.:normal=-normal
    q3=xyz.reshape(6,9,3)
    lengths=[np.linalg.norm((q3[:,-1]-q3[:,0]).mean(0))/8.,
             np.linalg.norm((q3[-1]-q3[0]).mean(0))/5.]
    heading=float(np.rad2deg(np.arcsin(np.clip(normal[2],-1.,1.))))
    residual=np.percentile(abs(delta@normal),95)
    report=dict(grid_xy_mm=list(map(float,lengths)),p95_px=float(dy),
          grid_z_mm=float(center[2]),center_px=left.mean(0).tolist(),
          plane_p95_mm=float(residual),normal=normal.tolist())
    if residual>max(6.,.01*center[2]) or max(abs(np.array(lengths)/pitch-1))>.07:
        return dict(report,status="REVIEW_GRID")
    if normal[1]<.55 or abs(normal[0])>.3 or heading<0. or heading>55.:
        return dict(report,status="NOT_HORIZONTAL_FOR_THIS_SETUP")
    midpoint=np.array([-r[0,3]/(2*r[0,0]),0.,0.])
    vec=center-midpoint
    height=float(normal@vec)
    offset=float(np.linalg.norm(vec-height*normal))
    return dict(report,status="OBSERVED",down_deg=heading,height_mm=height,
                grid_ground_range_mm=offset)


def main(count,pitch):
    require(1<=count<=20,"bounded check")
    cv2.setNumThreads(1)
    geom,cal=profile()
    h=HTTPConnection("127.0.0.1",18613,timeout=1.5)
    key=""
    try:
        for _ in range(count):
            a,f=receive(h,geom,key)
            key=a["key"]
            pair=[points(f[k].copy()) for k in ("left","right")]
            row=estimate(pair,cal,pitch)
            print(json.dumps(dict(row,frame=a["frame"]["id"]),allow_nan=False),flush=True)
    finally:h.close()


if __name__=="__main__":
    cmd=argparse.ArgumentParser(description=__doc__)
    cmd.add_argument("--count",type=int,default=3)
    cmd.add_argument("--pitch",type=float,required=True,help="measured pitch of one square in mm")
    main(**vars(cmd.parse_args()))
