"""Independent row-wise checks of mid-camera coordinates and strength.
Fixtures include a planar image with identical left eye and calibration.
"""
from temporal_exchange import ROOT
import sys
sys.path.insert(0,str(ROOT/"software/host_pc"))
from parallax_field_v9 import (np,cv2,grid,take,field,measured)
from relief_control import flat_copy
from silhouette_v71 import rot
from rigid_kernels_v9 import project_jacobian


def case(z):
    angle=.41
    n=np.array([.036,-1.,-np.tan(angle)])
    n/=np.linalg.norm(n)
    cam=(586.,588.,317.75,241.5,30.4,.1875)
    C=np.r_[-.012*z,.017*z,z]
    B=cam[-2]
    H=73.
    b=-n@C+H*.5
    f=np.cross(n,[1.,0.,0.]);f/=np.linalg.norm(f)
    basis=np.column_stack((f,np.cross(n,f)))
    scene=n,b,basis,cam
    q=np.r_[basis.T@C,.72,165.,114.,H]
    return q,scene


def make(q,scene,eye,dy,shape):
    # Independent fixture: draw each visible planar face with fixed radiance,
    # render the edge profile by 6x area sampling and optical smoothing.
    n,b,basis,cam=scene
    uv=project_jacobian(q,*scene,eye)[0]+[0.,dy*eye]
    box_center=(q[:2]-np.r_[cam[-2]*eye,0.,0.]@basis)@rot(q[2])
    faces=[[1,3,7,5],([0,1,3,2] if box_center[0]>0 else [4,5,7,6]),
           ([0,1,5,4] if box_center[1]>0 else [2,3,7,6])]
    s=6
    img=np.full((shape[0]*s,shape[1]*s),62,"u1")
    for f,level in zip(faces,(225,137,192)):
        p=np.rint(((uv[f]+.5)*s-.5)*16).astype("i")
        cv2.fillConvexPoly(img,p,level,shift=4)
    return cv2.GaussianBlur(cv2.resize(img,shape[::-1],interpolation=cv2.INTER_AREA),(7,7),.8)


def test(z):
    shape=(480,640)
    q,scene=case(z)
    n,b,basis,(fx,fy,cx,cy,B,dcx)=scene
    g=grid(q,scene,shape,.5)
    e=g["on"]
    x,y=g["x"][e],g["y"][e]
    ray=np.column_stack(((x-cx+.5*dcx)/fx,(y-cy)/fy,np.ones(len(x))))
    xyz=np.r_[.5*B,0.,0.]+ray*(fx*B/(g["flat"][e]+g["delta"][e]))[:,None]
    # Reproject the points onto each camera and check box support.
    for k in (0.,1.):
        mapped=fx*(xyz[:,0]-k*B)/xyz[:,2]+cx-k*dcx
        assert np.max(abs(mapped-x-(.5-k)*(g["flat"][e]+g["delta"][e]+dcx)))<1e-8
    local=np.column_stack(((xyz@basis-q[:2])@rot(q[2]),xyz@n+b-q[-1]/2.))
    assert np.max(abs(np.max(abs(local)/(q[3:]*.5),axis=1)-1.))<1e-8
    dy=.17
    full=[make(q,scene,k,dy,shape) for k in (0,1)]
    print_pair=(full[0],flat_copy(full[0],scene,dy))
    w=take(g,.85,scene,shape,dy)
    observed,flat=[field(ims,w,dy,(.004,.004)) for ims in (full,print_pair)]
    left=grid(q,scene,shape,0.)
    valid=np.full(shape,2,"u1")
    d=np.zeros(shape,"u2")
    outcomes=[]
    for strength in (1.,0.):
        d[left["y"],left["x"]]=np.rint(64*(dcx+left["flat"]+strength*left["delta"])).astype("u2")
        outcomes.append(measured(d,valid,left,dcx,.023,.004))
    print(z,[(i["relief"],round(i["strength"],4),round(i["se"],4),round(i["block_gain"],2))
        for i in (observed,flat,*outcomes)])
    assert not flat["relief"] and abs(flat["strength"])<.23
    assert not outcomes[1]["relief"] and outcomes[0]["relief"]
    assert abs(observed["strength"]-1.)<.28
    try:measured(d,valid|16,left,dcx,.023,.004)
    except ValueError as e:assert str(e)=="few_measurements"
    else:raise AssertionError("used filled depth")
    return observed["relief"]


if __name__=="__main__":
    cv2.setNumThreads(1)
    flags=[test(z) for z in (500,1000,2000,3000)]
    assert flags[2:]==[True,True]
    print("PASS mid-ray support, tilted plane, exposure displacement, planar print, Q6, filled flags",flags)

