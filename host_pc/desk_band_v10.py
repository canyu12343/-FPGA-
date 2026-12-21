"""Symmetric, spatially verified support registration for measured Q6.

Use the two spatially filtered luminance fields for the alignment score only.
An independent subset of *unfiltered* original depths is required at the end.
No fitted plane or optical flow can be substituted for a missing Q6 sample.
"""
from support_phase_v10 import (np,cv2,need,scene,coeff,rays,angle,project_seed,unpack,
                               project_jacobian,scene_dict,FAIL)
from distributed_desk_v9 import observe,sites

def register(images,q,c,initial,pose,noise,blur=.90):
    cam=initial[-1]
    old=coeff(initial)
    poly=project_jacobian(pose,*initial,0)[0]
    border=rays(poly,cam)
    y,x,A,k,groups,raw=sites(q,c,cam,old,noise,poly,nmax=24576)
    h,w=q.shape
    # The shadow cells do not contribute to the image fit. Their FPGA
    # disparities must still agree with the transported support.
    reserve=((x//16+3*(y//16))%5)==1
    need(np.count_nonzero(reserve)>=48 and np.ptp(y[reserve])>=h*.16,"no_check_cells")
    validation=A[reserve],raw[reserve]
    y,x,A,k,groups,raw=(a[~reserve] for a in (y,x,A,k,groups,raw))
    need(min((x-k).min(),x.min())>=6 and max((x-k).max(),x.max())<w-6,"unsafe_filter")
    if blur:
        images=tuple(cv2.GaussianBlur(f.astype("f"),(7,7),blur) for f in images)
    addr=tuple((y*w+u)[:,None]+np.arange(-6,7) for u in (x,x-k))
    target=A@old
    step_limit=np.maximum(.025*target,max(.12,5.*noise))
    z=np.r_[old,0.]
    for i in range(28):
        delta,score,inv,sig,corr=observe(images,addr,A,k,cam,z)
        shift=float(max(np.max(abs(A@delta[:3])),abs(delta[3])))
        need(np.isfinite(delta).all() and np.isfinite(shift),"bad_jacobian")
        if shift<.0001:break
        z+=delta
        need(np.max(abs(A@z[:3]-target)/step_limit)<=1. and abs(z[3])<=.65,"conflicting_desk")
    else:raise ValueError("not_converged")
    p=z[:3]
    fresh=scene(p,cam)
    move=angle(initial,fresh)
    need(move<1.5 and fresh[1]>pose[5] and .75<=corr<=1.00001,"unsupported_plane")
    groups,idx=np.unique(groups,return_inverse=True)
    need(len(groups)>=6,"few_sectors")
    combined=np.zeros((len(groups),score.shape[1]))
    np.add.at(combined,idx,score)
    influence=(combined@inv)[:,:4]
    J=(np.eye(3)-np.outer(fresh[0],fresh[0]))/np.linalg.norm(p)
    matrices=(influence.T@influence,inv[:4,:4]*sig**2)
    rms=float(np.sqrt(max(np.max(np.sum((border@V[:3,:3])*border,axis=1)) for V in matrices)))
    angular=float(np.degrees(np.sqrt(max(np.trace(J@V[:3,:3]@J.T) for V in matrices))))
    sy=float(np.sqrt(max(v[3,3] for v in matrices)))
    need(0.<rms and 0.<angular and np.isfinite([rms,angular,sy]).all(),"bad_covariance")
    def agreement(T,d):
        e=np.abs(T@p-d)
        hit=float(np.mean(e<=max(4.*noise,.08)))
        err=float(np.median(e))
        need(hit>=.65 and err<=max(3.*noise,.08),"weak_votes")
        return hit,err
    used=agreement(A,raw)
    shadow=agreement(*validation)
    return fresh,dict(samples=len(A),regions=len(groups),shift_y_px=float(z[3]),shift_sigma_px=sy,
              movement_deg=move,iterations=i+1,sigma_px=rms,sigma_angle_deg=angular,
              error_px=max(used[1],shadow[1]),correlation=corr,support=min(used[0],shadow[0]),
              maximum_change_px=float(np.max(abs(border@(p-old)))),reserved=len(validation[0]),
              reserve_support=shadow[0],reserve_med_px=shadow[1],blur_px=blur)

def align(images,q,c,record,blur=.9):
    fresh,stats=register(images,q,c,unpack(record["initial_table"]),np.array(record["raw"]),record["sigma"],blur)
    return project_seed(record,fresh,stats)
