"""Synthetic stereo geometry for the floor diagnostic, without camera access."""
from check_live_alignment import field,np,require,cv2
from check_floor_pose import estimate,points


def main():
    cv2.setNumThreads(1)
    _,cal=field.manifest()
    p,r=[np.asarray(cal[k]) for k in ("P1","P2")]
    grid=np.mgrid[-4:5,-2.5:3.5].T.reshape(-1,2)*24.
    mid=-r[0,3]/(2*r[0,0])
    def rays(deg):
        t=np.deg2rad(deg)
        X=np.column_stack([mid+grid[:,0],np.full(54,320.),700.-grid[:,1]])
        X=X@np.array([[1.,0.,0.],[0.,np.cos(t),np.sin(t)],[0.,-np.sin(t),np.cos(t)]])
        out=[]
        for proj in (p,r):
            a=np.column_stack([X,np.ones(54)])@proj.T
            out.append(a[:,:2]/a[:,2:])
        return out
    for ang in (7,18,25,31):
        pair=rays(ang)
        rep=estimate(pair,cal,24.)
        require(rep["status"]=="OBSERVED" and abs(rep["down_deg"]-ang)<1.e-6 and
            abs(rep["height_mm"]-320)<1.e-6 and abs(rep["grid_ground_range_mm"]-700)<1.e-6,
            "floor pose")
    require(estimate(rays(77),cal,24.)["status"]=="NOT_HORIZONTAL_FOR_THIS_SETUP","standing")
    require(estimate([None,pair[1]],cal,24.)["status"]=="NEED_BOTH_GRIDS","occluded")
    require(estimate(pair[::-1],cal,24.)["status"]=="REVIEW_RECTIFICATION","eye order")
    require(estimate(pair,cal,18.)["status"]=="REVIEW_GRID","wrong checker pitch")
    require(points(np.full((480,640),128,np.uint8)) is None,"uniform wall")
    print("PASS floor pitch, height, range, wrong orientation, scale, clipping and eye order")


if __name__=="__main__":main()
