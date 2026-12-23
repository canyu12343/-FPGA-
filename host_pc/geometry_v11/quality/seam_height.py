"""Physical top and floor-contact lines of an accepted cuboid.

Keep the horizontal edges, the attitude and the stereo scale. Sweep each
vertical end plane in millimetres along the common vertical. All eligible
walls and both views vote in that single physical coordinate. No reference
frame, row index or known box dimensions are available here.
"""
from dataclasses import dataclass
import cv2
import numpy as np
from .. import panels,measure
from ..panels import need
from ..joint import lines
from ..optics.projective import Pose


@dataclass(frozen=True)
class Wall:
    first: int
    last: int
    length: float
    slope: float


def walls(pose):
    xyz=pose.points()
    uv=lines.projection(xyz,pose.cam)
    facing=lines.facing(xyz,pose.cam)
    for sign,j in zip(*np.nonzero(facing)):
        if j==0:continue
        a=int(sign)<<int(j)
        b=a+(6^(1<<int(j)))
        # The edge position must be sensitive to a vertical motion.
        basis=uv[:,b]-uv[:,a]
        length=np.linalg.norm(basis,axis=1)
        vertical=.5*(uv[:,b+1]-uv[:,b]+uv[:,a+1]-uv[:,a])
        cross=basis[:,0]*vertical[:,1]-basis[:,1]*vertical[:,0]
        slope=np.abs(cross)/np.maximum(length,1.e-7)/pose.side[0]
        if length.min()>=22. and slope.min()*pose.side[0]>=18.:
            yield Wall(a,b,float(length.min()),float(np.mean(slope)))


def profile(image,points):
    return cv2.remap(image,np.ascontiguousarray(points,dtype="f"),None,cv2.INTER_LINEAR,
                     borderMode=cv2.BORDER_REPLICATE).astype("f")


def separable(pose,wall):
    """Two projected folds closer than the extent of two probe windows
    can swap order. In that case a sharp response is not an assignment.
    """
    xyz=pose.points()
    if not lines.facing(xyz,pose.cam)[1,0]:return True
    roof=lines.projection(xyz,pose.cam)
    i,j=wall.first+1,wall.last+1
    opposite=6^(i^j)
    normal=(roof[:,j]-roof[:,i])[:,::-1]*[-1.,1.]
    normal/=np.linalg.norm(normal,axis=1,keepdims=True)
    displacement=roof[:,[i^opposite,j^opposite]]-roof[:,[i,j]]
    depth=abs(np.sum(normal[:,None]*displacement,axis=2))
    return bool(depth.min()>2.*3.2)


def curve(image,pose,wall,end,eye,grid):
    """Signed contrasts measured perpendicular to each projected end edge.

    Each column has a bounded vote. Opposite polarities in the same band
    count against each other. Weak or nonpersistent gradients lose weight.
    """
    n=int(np.clip(wall.length*.65,18,100))
    s=np.linspace(.09,.91,n)
    x=pose.points()
    base=x[wall.first+end]*(1.-s[:,None])+x[wall.last+end]*s[:,None]
    origin=base[None]+grid[:,None,None]*pose.axes[0]
    uv=panels.project(origin,pose.cam,eye)
    along=uv[:,-1]-uv[:,0]
    normal=np.stack([-along[:,1],along[:,0]],1)
    normal/=np.linalg.norm(normal,axis=1,keepdims=True)
    usable=np.all((uv>4.)&(uv<[635.,475.]),axis=(1,2))
    def cut(d):return profile(image,uv+d*normal[:,None])
    a,b,c,d,e,f=[cut(k) for k in (-3.2,-1.45,-.65,.65,1.45,3.2)]
    mid=e-b
    strong=d-c
    flank=np.abs(a-b)+np.abs(f-e)
    strength=np.minimum(np.abs(strong),.85*np.abs(mid))
    w=np.minimum(strength,22.)/(1.+flank/18.)
    score=np.where(strong*mid>0.,np.sign(mid)*w,0.)
    segments=np.stack([part.mean(axis=1) for part in np.array_split(score,6,axis=1)],axis=1)
    consensus=.5*np.mean(segments,axis=1)+.5*np.median(segments,axis=1)
    reliable=np.mean(np.sign(consensus)[:,None]*segments>1.5,axis=1)
    return np.where(usable,np.abs(consensus)*reliable,0.)


def peak(x,v,radius):
    i=int(v.argmax())
    if i<=0 or i>=len(v)-1 or v[i]<1.e-6:return None
    before,top,after=v[i-1:i+2]
    frac=np.clip(.5*(after-before)/max(1.e-8,2.*top-before-after),-.5,.5)
    h=float(x[i]+frac*(x[1]-x[0]))
    other=v[np.abs(x-h)>radius]
    gap=1.-float(other.max()/top) if len(other) else 1.
    return h,float(top),gap


def sweep(eyes,pose,end):
    """No averaging over a disagreement between the two sensors."""
    faces=[w for w in walls(pose) if not end or separable(pose,w)]
    need(faces,"no_contact_lines")
    slope=max(w.slope for w in faces)
    radius=min(.22*pose.side[0],16./slope)
    n=int(np.ceil(radius*slope*4.))
    x=np.linspace(-radius,radius,2*n+1)
    values=np.zeros((2,len(x)))
    contributions=0.
    for face in faces:
        pair=np.stack([curve(m,pose,face,end,i,x) for i,m in enumerate(eyes)])
        weight=np.sqrt(face.length)*face.slope/slope
        values+=weight*pair
        contributions+=weight
    values/=contributions
    maxima=[peak(x,v,2.5/slope) for v in values]
    joint=peak(x,np.sqrt(values[0]*values[1]),2.5/slope)
    need(joint and all(maxima),"no_step")
    distance=max(abs(joint[0]-m[0]) for m in maxima)*slope
    best=min(m[1] for m in maxima)
    return dict(mm=joint[0],score=joint[1],gap=joint[2],slope=slope,eye_distance_px=distance,
                walls=len(faces),per_eye=maxima,
                stable=bool(distance<1.1 and best>2. and joint[2]>.12 and joint[1]>2.))


def observe(eyes,model,cam):
    pose=Pose.read(model["corners"],cam)
    def apply(i):
        try:return sweep(eyes,pose,i)
        except measure.NUMERIC as exc:return dict(reason=str(exc)[:60],stable=False)
    return dict(bottom=apply(0),top=apply(1))


def rebuild(cam,model,observation,mode):
    """Shift only the supported end plane(s). Never modify the input model."""
    pose=Pose.read(model["corners"],cam)
    bottom,top=observation["bottom"],observation["top"]
    if mode=="ground":
        need(bottom["stable"],"unsupported_foot")
        lo,hi=bottom["mm"],0.
    elif mode=="both":
        need(bottom["stable"] and top["stable"],"unsupported_pair")
        lo,hi=bottom["mm"],top["mm"]
    elif mode=="rim":
        need(top["stable"],"unsupported_rim")
        lo,hi=0.,top["mm"]
    else:raise ValueError("motion mode")
    height=pose.side[0]+hi-lo
    need(abs(height/pose.side[0]-1.)<=.2 and height>1.,"height_conflict")
    corners=pose.points()
    corners[::2]+=pose.axes[0]*lo
    corners[1::2]+=pose.axes[0]*hi
    box=measure.geometry([*pose.side[1:],height],corners,cam)
    return dict(box,method=model["method"])
