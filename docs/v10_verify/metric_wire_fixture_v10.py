"""Synthetic RAW VGA stereo (raw sensor grids, Brown distortion, no boxes read from disk).

The dimension labels never enter either receiver or solver. Render in
millimetres with the sensor model of a frozen analytical fixture. Noise and
both table and parcel patterns are evaluated independently at each ray hit.
"""
import numpy as np
from physical_profile_v10 import cv2,cp
CASES={
    "near":(168.,87.,96.,570.,31.,25.,0.,False),
    "empty":(168.,87.,96.,570.,31.,25.,0.,True),
    "white":(182.,78.,100.,680.,-39.,21.,0.,False),
    "cut":(184.,109.,88.,550.,34.,22.,252.,False),
    "one":(248.,131.,145.,990.,-24.,32.,-23.,False),
}
def parameters(v,case):
    width,depth,height,distance,yaw,pitch,offset,empty=CASES[case]
    a,t=np.deg2rad([pitch,yaw])
    down=np.array([0.,np.cos(a),np.sin(a)])
    right=np.array([1.,0.,0.])
    along=np.cross(right,down)
    M=np.stack((right*np.cos(t)+along*np.sin(t),-right*np.sin(t)+along*np.cos(t),-down),axis=1)
    C=np.array([offset,0.,distance]);size=np.array([width,depth,height])
    return C,size,M,down,C@down+.5*height,empty
def canvas(v,case):
    C,size,M,down,h,empty=parameters(v,case)
    sensor=cp.validated_camera(v)
    rng=np.random.default_rng(95160)
    fields=[]
    for sigma in (.78,2.4):
        img=rng.standard_normal((768,768)).astype("f")
        a=cv2.GaussianBlur(img,(0,0),sigma)
        fields.append(a/a.std())
    field=.76*fields[0]+.4*fields[1]
    def pattern(a,b,scale):
        x=(a*scale+303.5).astype("f")
        y=(b*scale+251.5).astype("f")
        return cv2.remap(field,x,y,cv2.INTER_LINEAR,borderMode=cv2.BORDER_WRAP).reshape(-1)
    images=np.empty((480,640,2),"u1")
    for j in range(2):
        k=str(j+1)
        K,D,R=[np.array(v[tag+k]) for tag in "KDR"]
        o=np.array([j*sensor["baseline_mm"],0.,0.])
        b=(o-C)@M
        for y0 in range(0,480,40):
            yy,xx=np.mgrid[y0:y0+40,:640]
            uv=np.stack((xx,yy),axis=-1).astype(float).reshape(-1,1,2)
            xy=cv2.undistortPointsIter(uv,K,D,R,None,
                (cv2.TERM_CRITERIA_EPS|cv2.TERM_CRITERIA_MAX_ITER,32,1.e-12)).reshape(-1,2)
            ray=np.column_stack([xy,np.ones(len(xy))])
            local=ray@M
            inv=1./np.where(abs(local)<1.e-10,1.e-10,local)
            p=(-size*.5-b)*inv
            q=(size*.5-b)*inv
            entry=np.minimum(p,q)
            z=entry.max(axis=1)
            face=entry.argmax(axis=1)
            table=(h-o@down)/np.maximum(.015,ray@down)
            visible=(z>0.)&(z<np.maximum(p,q).min(axis=1))&(z<table)&(not empty)
            # A fixed texture atlas in material coordinates makes the two
            # views correspond without ever using any estimated disparity.
            points=o+ray*table[:,None]
            lum=74.+22.*pattern(points[:,0],points[:,2],.53)
            if np.any(visible):
                points=b+z[:,None]*local
                for axis,base in enumerate((140.,184.,219.)):
                    take=visible&(face==axis)
                    if not np.any(take):continue
                    a=points[take,(axis+1)%3]
                    b2=points[take,(axis+2)%3]
                    contrast=2. if case=="white" else 20.
                    val=base+contrast*pattern(a,b2,.80)
                    if case!="white":
                        ink=(np.abs(a)<size[(axis+1)%3]*.26)&(np.abs(b2)<size[(axis+2)%3]*.17)&(np.mod(a+115,12.)<4.)
                        val[ink]-=63.
                    lum[take]=val
            images[y0:y0+40,:,j]=np.clip(np.rint(lum.reshape(40,640)),0,255)
        a=cv2.GaussianBlur(images[:,:,j],(5,5),.72).astype("f")
        a*=1.-.014*j
        a+=rng.normal(0.,1.45,a.shape).astype("f")
        images[:,:,j]=np.clip(np.rint(a),0,255)
    return images
def score(name,result):
    width,depth,height,z,_,_,x,_=CASES[name]
    goal="reject" if name in ("empty","cut") else "estimate"
    b=result["box"]
    if b is None:return dict(task=goal,accepted=False,pass_case=goal=="reject",reason=result["reason"])
    true=np.array([width,depth,height,width*depth*height])
    fit=np.array([b[k] for k in ("L_mm","W_mm","H_mm","V_mm3")])
    errors=abs(fit/true-1)*100
    limit=1. if z<=600 else 1.5
    return dict(task=goal,expected=true.tolist(),accepted=True,measured=fit.tolist(),errors_pct=errors.tolist(),
        center_error_mm=float(np.linalg.norm(np.asarray(b["center_mm"])-[x,0.,z])),
        strict_gate_percent=limit,pass_case=bool(goal=="estimate" and np.max(errors)<limit))
