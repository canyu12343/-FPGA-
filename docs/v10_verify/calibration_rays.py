"""Conditional effect of changing a fitted *pair* of camera models.

Project the same 3-D points to the original sensor arrays. Map exactly those
fixed coordinates using each other calibration. Compare in one rectified left
coordinate system. There is no search for corresponding image pixels.
"""
from train_io import np, cv2, require
from camera_envelope_v9 import extent

FIELDS = tuple(t+e for e in ("1","2") for t in "KDRP")

def lens(src):
    p = {key:np.asarray(src[key], dtype=float) for key in FIELDS}
    for i in ("1","2"):
        k,d,r,m = [p[key+i] for key in "KDRP"]
        require(all(np.isfinite(a).all() for a in (k,d,r,m)) and k.shape==r.shape==(3,3) and
                m.shape==(3,4) and d.size in (4,5,8,12,14) and
                np.allclose(k[2],(0,0,1)) and np.allclose(m[2],(0,0,1,0)) and
                min(k[0,0],k[1,1],m[0,0],m[1,1])>0. and abs(k[0,1])+abs(k[1,0])<1.e-8 and
                abs(m[0,1])+abs(m[1,0])+abs(m[1,3])<1.e-8 and
                np.allclose(r.T @ r,np.eye(3),rtol=0,atol=1.e-6) and np.linalg.det(r)>0., "invalid_lens")
    x,y = p["P1"],p["P2"]
    require(np.allclose(x[:,[0,1]],y[:,[0,1]]) and np.allclose(x[1:],y[1:]) and
            abs(x[0,3])<1.e-8 and y[0,3]<0., "bad_epipolar_pair")
    return p

def params(data):
    a,b = data["P1"],data["P2"]
    return np.array([a[0,0],a[1,1],a[0,2],a[1,2],-b[0,3]/b[0,0],a[0,2]-b[0,2]])

def sensor(xyz, data, shape):
    xyz = np.asarray(xyz,dtype=float)
    require(xyz.ndim==2 and xyz.shape[1]==3 and np.isfinite(xyz).all() and np.all(xyz[:,2]>0.),"invalid_target")
    uv = []
    for i in ("1","2"):
        k,d,r,m = [data[key+i] for key in "KDRP"]
        # P2[0,3]/fx == -B in millimetres. Account for it once only.
        v = (xyz + [m[0,3]/m[0,0],0.,0.]) @ r
        require(np.all(v[:,2]>0.),"rays_behind_camera")
        z = np.zeros(3)
        raw = cv2.projectPoints(v,z,z,k,d)[0].reshape(-1,2)
        corner = xyz @ m[:,:3].T + m[:,3]
        for arr in (raw,corner[:,:2]/corner[:,2:]):
            require(np.all(arr>=0.) and np.all(arr<=np.asarray(shape)-1.),"unsupported_sensor_footprint")
        uv.append(raw)
    return uv

def perturb(uv, truth, alt):
    rect=[]
    for e,raw in enumerate(uv,1):
        k,d,r,m = [alt[key+str(e)] for key in "KDRP"]
        p = cv2.undistortPointsIter(raw[:,None],k,d,r,m,
                (cv2.TERM_CRITERIA_EPS+cv2.TERM_CRITERIA_MAX_ITER,80,1.e-11))[:,0]
        require(np.isfinite(p).all(),"invalid_inverse")
        # Reject an ambiguous numerical inverse instead of silently using it.
        v = np.column_stack((p,np.ones(len(p)))) @ np.linalg.inv(m[:,:3]).T @ r
        back = cv2.projectPoints(v,np.zeros(3),np.zeros(3),k,d)[0][:,0]
        require(np.max(np.abs(raw-back))<1.e-5,"noninvertible_ray")
        rect.append(p)
    l,r=rect
    fx,fy,cx,cy,B,dc = params(alt)
    denom = l[:,0]-r[:,0]-dc
    require(np.all(denom>0.),"nonpositive_alternate_depth")
    z=fx*B/denom
    # Fixed left-bearing convention, same as the Q6 workstation.
    xp=np.column_stack(((l[:,0]-cx)*z/fx,(l[:,1]-cy)*z/fy,z))
    ref=xp @ alt["R1"] @ truth["R1"].T
    require(np.all(ref[:,2]>0.) and np.isfinite(ref).all(),"invalid_alternate")
    return ref,l[:,1]-r[:,1]

def jackknife(rows):
    x=np.array(rows,float)
    n=len(x)
    require(n>2 and x.ndim==2 and np.isfinite(x).all(),"missing_jackknife_folds")
    u=x-x.mean(0)
    cov=u.T@u*((n-1.)/n)
    return dict(n=n,typical=np.median(x,axis=0).tolist(),min=x.min(0).tolist(),max=x.max(0).tolist(),
                worst=np.max(np.abs(x),axis=0).tolist(),spread=np.sqrt(np.diag(cov)).tolist(),
                covariance=cov.tolist())

def audit(points, base, alts, shape, weights=None):
    p=np.asarray(points,float)
    fixed=sensor(p,base,shape)
    check,res=perturb(fixed,base,base)
    require(np.allclose(check,p,atol=1.e-5,rtol=1.e-8) and max(abs(res))<1.e-5,"nominal_roundtrip")
    data,dy=zip(*(perturb(fixed,base,a) for a in alts))
    data=np.array(data)
    if weights is None:weights=np.full(len(p),1./len(p))
    weights=np.asarray(weights,dtype=float)
    require(weights.shape==(len(p),) and np.isclose(weights.sum(),1.,atol=1.e-8,rtol=0)
            and np.all(weights>=0.), "invalid_fixed_weights")
    delta=np.einsum('ijk,j->ik',data-p,weights)
    test=np.linalg.norm(delta,axis=1)
    out=dict(centroid_delta_mm=jackknife(delta),max_centroid_shift_mm=float(max(test)),
             worst_pose_index=int(np.argmax(test)),max_vertical_px=float(np.max(np.abs(dy))))
    if len(points)==8:
        initial=extent(p[None])[0]
        require(min(initial)>0.,"collapsed_edges")
        err=100.*(extent(data)/initial-1.)
        out.update(axes_pct=jackknife(err),worst_extent_index=int(np.argmax(abs(err))//4))
    return out
