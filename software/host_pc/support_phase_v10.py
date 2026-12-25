"""Fit a measured table while separating the subpixel phase of a Q6 estimator.

The independent variable of the harmonics is the *predicted* plane phase.
Regressing against the observed Q6 code would feed the noise back into both
sides. No corrected disparity is synthesised. All evidence remains traceable
to reliable samples outside the box. Angles use the full rectified intrinsics.
"""
from silhouette_seed_v10 import np,cv2,need,unpack,scene_dict,project_jacobian,reliable,FAIL
from distributed_desk_v9 import plane as optical_plane
from desk_registration_v9 import transport
from relief_pair_v10 import mad

def rays(uv,cam):
    fx,fy,cx,cy=cam[:4]
    return np.column_stack(((uv[:,0]-cx)/fx,(uv[:,1]-cy)/fy,np.ones(len(uv))))

def scene(p,cam):
    mag=np.linalg.norm(p)
    need(np.isfinite(mag) and mag>.1 and abs(p[0])<mag*.55 and p[1]>.12*mag and p[2]>.04*mag,
         "unsupported_desk")
    n=-p/mag
    a=np.cross(n,[1.,0.,0.])
    a/=np.linalg.norm(a)
    return n,cam[0]*cam[4]/mag,np.column_stack((a,np.cross(n,a))),cam

def coeff(table):
    n,b,_,cam=table
    return -n*(cam[0]*cam[4]/b)

def angle(a,b):
    return float(np.degrees(np.arccos(np.clip(a[0]@b[0],-1.,1.))))

def measured_sites(q,c,table,poly,noise):
    cam=table[-1]
    h,w=q.shape
    fx,fy,cx,cy,B,dc=cam
    fb=fx*B
    border=np.zeros(q.shape,"u1")
    cv2.fillConvexPoly(border,cv2.convexHull(np.rint(16*poly).astype("i")),1,shift=4)
    clear=cv2.dilate(border,np.ones((31,31),"u1"))==0
    # Deterministic interlacing suppresses striping from periodic sensor inputs.
    rows,cols=np.mgrid[5:h-5:3,5:w-5:3]
    y=rows.ravel()+((cols.ravel()//3)%3)
    x=cols.ravel()+(((rows.ravel()//3)*2)%3)
    d=q[y,x]/64.-dc
    A=rays(np.column_stack((x,y)),cam)
    ref=A@coeff(table)
    eligible=(clear[y,x]&reliable(q[y,x],c[y,x])&(ref>fb/9000.)&(ref<fb/135.)&
              (x-d-dc>5.)&(abs(d-ref)<np.maximum(max(.15,5.*noise),ref*.022)))
    y,x,A,d,ref=[v[eligible] for v in (y,x,A,d,ref)]
    need(len(y)>=600 and np.ptp(y)>=h*.30 and np.ptp(x)>=w*.50,"unsupported_area")
    tile=np.maximum(1,np.floor(np.array([w,h])/24.).astype(int))
    group=(x//tile[0])+(y//tile[1])*32
    _,gid,tot=np.unique(group,return_inverse=True,return_counts=True)
    need(len(tot)>=64,"insufficient_regions")
    # Bound the influence of dense patches and each remaining correlation cell.
    balance=1./np.maximum(12,tot[gid])
    balance/=np.mean(balance)
    return A,d,gid,balance

def phase_fit(q,c,table,poly,noise,harmonics=2):
    cam=table[-1]
    dc=cam[-1]
    A,d,idx,bal=measured_sites(q,c,table,poly,noise)
    old=coeff(table)
    p=old.copy()
    for _ in range(6):
        t=2.*np.pi*(A@p+dc)
        columns=[A]
        for k in range(1,harmonics+1):
            columns.extend((np.sin(t*k)[:,None],np.cos(t*k)[:,None]))
        X=np.column_stack(columns)
        e=d-A@p
        sigma=max(.018,mad(e))
        w=bal/np.sqrt(1.+(e/(2.*sigma))**2)
        for it in range(3):
            M=X.T*w
            H=M@X
            H[3:,3:]+=np.eye(2*harmonics)*(.01*len(A))
            inv=np.linalg.inv(H)
            b=inv@(M@d)
            residual=d-X@b
            w=bal/(1.+(residual/(2.8*max(.018,mad(residual))))**2)
        step=np.max(abs(A@(b[:3]-p)))
        p=b[:3]
        if step<.0001:break
    need(step<.005 and np.linalg.norm(b[3:])<.25,"uncertain_phase")
    new=scene(p,cam)
    change=angle(table,new)
    need(change<=1.5,"unstable_normal")
    pred=A@p
    ok=float(np.mean(abs(pred-d)<max(.1,4.*noise)))
    need(ok>=.65,"few_measured_votes")
    # Cluster the score before forming the covariance. Never count the
    # overlapping 11x11 windows as independent depth experiments.
    score=np.zeros((idx.max()+1,len(b)))
    np.add.at(score,idx,(w*residual)[:,None]*X)
    U=(score@inv)[:,:3]
    cov=U.T@U
    model=inv[:3,:3]*max(.018,mad(residual))**2
    corner=rays(poly,cam)
    J=(np.eye(3)-np.outer(new[0],new[0]))/np.linalg.norm(p)
    sigma_d=max(np.sqrt(np.max(np.sum((corner@v)*corner,axis=1))) for v in (model,cov))
    sigma_a=max(np.sqrt(np.trace(J@v@J.T)) for v in (model,cov))
    need(np.isfinite([sigma_d,sigma_a]).all(),"uncertain_normal")
    diag=dict(harmonic=b[3:].tolist(),sigma_px=float(sigma_d),sigma_angle_deg=float(np.degrees(sigma_a)),
              support=ok,samples=len(d),regions=len(score),movement_deg=change,error_px=mad(d-pred),
              corrected_residual_px=mad(residual),maximum_change_px=float(np.max(abs(corner@(p-old)))))
    return new,diag

def project_seed(item,table,diag):
    orig=unpack(item["initial_table"])
    q=np.array(item["raw"])
    t=transport(q,orig,table)
    need(min(t[3:])>2.5 and t[5]<table[1]-3.,"bad_pose")
    return dict(item,table=scene_dict(table),start=t.tolist(),desk=diag)

def alternatives(images,q,c,item):
    table=unpack(item["initial_table"])
    pose=np.array(item["raw"])
    poly=project_jacobian(pose,*table,0)[0]
    sigma=item["sigma"]
    out={}
    for lab,h in (("q6_balanced",0),("q6_phase",2)):
        try:
            sc,data=phase_fit(q,c,table,poly,sigma,h)
            out[lab]=dict(table=scene_dict(sc),info=data)
        except FAIL as e:out[lab]=dict(reason=str(e) or type(e).__name__)
    try:
        t,d=optical_plane(images,q,c,pose,table,sigma)
        out["dense"]=dict(table=scene_dict(t),info=d)
    except FAIL as e:out["dense"]=dict(reason=str(e) or type(e).__name__)
    return out
