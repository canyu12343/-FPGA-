"""Binocular inverse rendering of an opaque rectangular prism.

Silhouette and crease locations are tied to the same pose and shape. A thin
top face can contribute to the *same pixel* as an upright face and a piece
of the background. No silhouette, depth, dimension or object ID is supplied.
The inputs are the camera, a candidate, raw Q6 evidence and registered luma.
"""
from dataclasses import dataclass
import cv2
import numpy as np
from scipy.special import expit
from geometry_v11 import measure
from geometry_v11.joint import lines,bundle
from geometry_v11.panels import need

# A Gaussian footprint approximated by a logistic CDF on signed distances.
# Exposed edges share one rendering. Each internal edge has complementary
# step weights on its two adjacent planes.
def regions(vertices,cam):
    eye=lines.facing(vertices,cam)
    out=[]
    for k,bit in enumerate(lines.BITS):
        if not eye[:,k].any():continue
        corner=bit if eye[1,k] else 0
        i,j=lines.BITS[lines.BITS!=bit]
        out.append(corner+np.array([0,i,i+j,j]))
    need(len(out)>=2,"single_visible_plane")
    return np.array(out)


def contour(uv,faces):
    a=uv[faces]
    b=np.roll(a,-1,axis=1)
    dp=b-a
    scale=np.linalg.norm(dp,axis=2)
    need(scale.min()>.25,"vanishing_edge")
    tangent=dp/scale[...,None]
    normal=tangent[:,:,[1,0]]*[-1.,1.]
    sign=np.sign(np.sum(normal*(a.mean(1)[:,None]-a),axis=2))
    need((sign==sign[:,:1]).all() and sign.all(),"folded_projection")
    return a,normal*sign[...,None],tangent,scale


def sample(img,uv,faces,limit):
    """Use actual sensor pixel centres. Never blur or resample the input."""
    h,w=img.shape
    need((uv>1.).all() and (uv<[w-2.,h-2.]).all(),"truncated_render")
    grid=np.zeros((h,w),"u1")
    for xy in uv[faces]:
        cv2.polylines(grid,[np.rint(xy*16.).astype(np.int32)],True,1,17,shift=4)
    y,x=np.nonzero(grid)
    need(len(x)>=550,"tiny_render")
    if len(x)>limit:
        subset=np.random.default_rng(817).choice(len(x),size=limit,replace=False)
        y,x=y[subset],x[subset]
    pixels=np.column_stack([x,y]).astype(float)
    level=img[y,x].astype(float)
    axis=(pixels-uv.mean(0))/np.maximum(10.,np.ptp(uv,axis=0))
    # A gradual radiance change in the backdrop. The basis is fixed when
    # the prism moves. None of it can propose a new boundary position.
    polar=(np.arctan2(axis[:,1],axis[:,0])/np.pi+1.)*6.
    phase=np.abs(polar[:,None]-np.arange(12.))
    basis=np.maximum(1.-np.minimum(phase,12.-phase),0.)
    return pixels,level,basis


def cover(xy,uv,faces,sigma,derivatives=True):
    """Pixel fractions and partial derivatives w.r.t. the eight corners."""
    a,n,t,s=contour(uv,faces)
    dx=xy[:,0]-a[:,:,0,None]
    dy=xy[:,1]-a[:,:,1,None]
    dist=dx*n[:,:,0,None]+dy*n[:,:,1,None]
    k=1.70/sigma
    step=expit(dist*k)
    fraction=np.prod(step,axis=1)
    if not derivatives:return fraction.T,None
    u=(dx*t[:,:,0,None]+dy*t[:,:,1,None])/s[:,:,None]
    # Change of signed distance when translating either endpoint equals
    # minus the inward normal times the corresponding linear coordinate.
    gain=-k*(1.-step)*fraction[:,None,:]
    return fraction.T,(gain*(1.-u),gain*u,n)


def shading(fraction,basis):
    return np.concatenate((fraction,(1.-np.sum(fraction,1,keepdims=True))*basis),axis=1)


def sensitivity(faces,detail,basis,coeff):
    start,end,n=detail
    back=basis@coeff[len(faces):]
    out=np.zeros((16,len(back)))
    # A change in face coverage replaces background radiance at this ray.
    # Opposite signs at an interior crease cancel the background term.
    for i,quad in enumerate(faces):
        diff=coeff[i]-back
        for j,side in enumerate(quad):
            prev=(j-1)%4
            out[2*side]+=diff*(n[i,j,0]*start[i,j]+n[i,prev,0]*end[i,prev])
            out[2*side+1]+=diff*(n[i,j,1]*start[i,j]+n[i,prev,1]*end[i,prev])
    return out.T


def robust(e):
    """Loss in luma units. Bounded influence of printed areas and texture."""
    d=1.+(e/12.)**2
    weight=1./d
    return np.sum(np.log(d))*72.,weight


@dataclass
class Exposure:
    pixels:np.ndarray
    signal:np.ndarray
    basis:np.ndarray
    faces:np.ndarray

    def model(self,uv,sigma,seed=None,cycles=3):
        frac,detail=cover(self.pixels,uv,self.faces,sigma)
        A=shading(frac,self.basis)
        w=np.ones(len(A))
        signal=self.signal
        if seed is not None:w=robust(A@seed-signal)[1]
        # Small diagonal keeps optically invisible, edge-on patches from
        # destabilizing the visible ones. The reference comes from the data.
        reference=np.full(A.shape[1],np.median(signal))
        regular=.02*np.eye(len(reference))
        for i in range(cycles):
            At=A.T*w
            levels=np.linalg.solve(At@A+regular,At@signal+regular@reference)
            err=A@levels-signal
            loss,w=robust(err)
        return loss,levels,A,err,w,detail

    def normal(self,uv,sigma,du,seed=None):
        loss,levels,A,err,w,detail=self.model(uv,sigma,seed)
        change=sensitivity(self.faces,detail,self.basis,levels)@du
        J=change.T*w
        difference=np.linalg.solve((A.T*w)@A+.02*np.eye(len(levels)),(J@A).T)
        base=change-A@difference
        J=base.T*w
        return loss,levels,J@base,J@err


def setup(vertices,cam,eyes,limit=5200):
    faces=regions(vertices,cam)
    uv=lines.projection(vertices,cam)
    return [Exposure(*sample(img,v,faces,limit),faces) for v,img in zip(uv,eyes)]


class Pose:
    """Well-scaled subpixel variables: centre, inverse range, rotation and sides.

    The length coordinate is angular size. Changing the disparity of the
    centroid scales the entire projection, so a depth correction is not
    penalized by the apparent length prior. Rotation about the vertical is
    never supplied by the fixture.
    """
    def __init__(self,c,vertices):
        self.c=c
        self.axes,sides=lines.basis(vertices)
        self.mean=vertices.mean(0)
        self.d=c.F*c.B/self.mean[2]
        self.sizes=sides*self.d/c.B
        self.xyz=self.mean*(self.d/c.B)
        self.radius=np.linalg.norm(self.sizes)
        self.up=np.sign(self.axes[0]@c.n)
        self.proj=lines.projection(vertices,c.cam)
        need(abs(self.axes[0]@c.n)>.95,"base_not_horizontal")
        self.units=np.array([1.,1.,.10,1.,1.,1.,1.,1.,1.,.25])

    def eval(self,x):
        v=self.units*x
        proj_scale=self.c.B/(self.d+v[2])
        r=cv2.Rodrigues(v[3:6]/self.radius)[0]
        sides=(self.sizes+v[6:9])
        center=self.xyz+[v[0],v[1],0.]
        basis=self.axes@r.T
        xyz=proj_scale*(center+(lines.COEFFICIENTS-.5)@(basis*sides[:,None]))
        uv=lines.projection(xyz,self.c.cam)
        uv[1,:,1]+=v[9]
        return xyz,uv,basis

    def prior(self,x,p,basis):
        v=self.units*x
        # A single floor normal and height. A flexible prior is essential:
        # ground and near objects share an imperfect disparity calibration.
        normal=(self.up*basis[0]-self.c.n)/.007
        foot=p[::2] if self.up>0 else p[1::2]
        dy=(foot.mean(0)@self.c.n+self.c.h)
        expected=dy/max(2.8,self.mean[2]*.007)
        return np.concatenate((normal,[expected,v[9]/.46,v[2]/.28],
            v[:2]/5.,v[3:6]/(.15*self.radius),v[6:9]/(.16*self.sizes)))

    def allowed(self,x):
        v=self.units*x
        if abs(v[2])>min(.55,.09*self.d) or max(abs(v[:2]))>10.:return False
        if abs(v[-1])>1.4 or np.linalg.norm(v[3:6])>.26*self.radius:return False
        if np.max(abs(v[6:9])/self.sizes)>.27:return False
        return True


class Objective:
    def __init__(self,c,ev,seed,limit=5200):
        self.c=c
        self.pose=Pose(c,seed)
        self.initial=seed
        self.eyes=setup(seed,c.cam,ev.eyes,limit=limit)
        self.rays=bundle.quantized_observations(c.cam,seed,*ev.observed)
        need(sum(self.rays.counts)>=8,"no_interior_depth")
        self.photo=[min(2.,5200./len(eye.signal))/(12.**2*7.) for eye in self.eyes]

    def estimate(self,x):
        xyz,uv,basis=self.pose.eval(x)
        rate=self.rays.error(xyz,self.c.cam)
        prior=self.pose.prior(x,xyz,basis)
        return xyz,uv,rate,prior

    def terms(self,x,linear):
        xyz,uv,res,prior=self.estimate(x)
        need(self.pose.allowed(x),"large_trial")
        need(np.array_equal(regions(xyz,self.c.cam),self.eyes[0].faces),"plane_changed_visibility")
        weight=self.rays.inverse_sigma**2
        # Keep weights comparable over diverse texture densities.
        norm=1.+(res/.18)**2
        loss=.5*(weight@np.log(norm))*.18**2+.5*(prior@prior)
        if not linear:return loss,uv
        inc=np.eye(len(x))*1.e-4
        q=[self.estimate(x+t) for t in inc]
        Jp=(np.array([e[3] for e in q])-prior)*1.e4
        Jr=(np.array([e[2] for e in q])-res)*1.e4
        Ju=((np.array([e[1] for e in q])-uv)*1.e4).reshape(len(x),2,16).transpose(1,2,0)
        W=Jr*(weight/norm)
        return loss,uv,Ju,W@Jr.T+Jp@Jp.T,W@res+Jp@prior

    def step(self,x,sigma):
        loss,uv,du,H,g=self.terms(x,True)
        levels=[]
        for j,e in enumerate(self.eyes):
            cost,k,L,v=e.normal(uv[j],sigma[j],du[j])
            s=self.photo[j]
            loss+=s*cost
            g+=s*v
            H+=s*L
            levels.append(k)
        return loss,H,g,levels

    def check(self,trial,sigma,levels):
        if not self.pose.allowed(trial):return np.inf
        try:
            loss,uv=self.terms(trial,False)
            for j,eye in enumerate(self.eyes):
                v=eye.model(uv[j],sigma[j],levels[j],cycles=2)[0]
                loss+=self.photo[j]*v
            return loss
        except measure.NUMERIC:
            return np.inf

    def fit(self):
        x=np.zeros(10)
        damping=.04
        accepted=0
        stages=[]
        for initial in (2.10,1.25,None):
            if initial is not None:sigma=[initial]*2
            else:
                uv=self.pose.eval(x)[1]
                sigma=[min((.77,1.0,1.25,1.5),
                           key=lambda s:eye.model(uv[j],s)[0]) for j,eye in enumerate(self.eyes)]
            for _ in range(7):
                old,H,g,levels=self.step(x,sigma)
                accepted_step=False
                for k in range(6):
                    system=H+damping*np.diag(.10+H.diagonal())
                    delta=-np.linalg.solve(system,g)
                    delta/=max(1.,np.linalg.norm(delta)/4.)
                    cost=self.check(x+delta,sigma,levels)
                    if cost<old:
                        x+=delta
                        damping=max(.0005,damping*.4)
                        accepted+=1
                        accepted_step=True
                        break
                    damping=min(80.,damping*4.)
                if not accepted_step or np.linalg.norm(delta)<.018:break
            stages.append(round(float(min(old,cost)),3))
            damping=min(.10,damping)
        return x,dict(footprint=sigma,steps=accepted,objective=stages)

    def solution(self):
        x,notes=self.fit()
        xyz,uv,raw,pri=self.estimate(x)
        dims=lines.basis(xyz)[1]
        projected=lines.projection(xyz,self.c.cam)
        before=float(np.median(abs(self.estimate(np.zeros(10))[2])))
        obs=float(np.median(abs(raw)))
        move=float(np.max(np.linalg.norm(projected-self.pose.proj,axis=2)))
        gain=obs-before
        result=measure.geometry(dims[[1,2,0]],xyz,self.c.cam)
        notes.update(start_px=before,final_px=obs,gain=gain,shift_px=move,
                     change=(self.pose.units*x).tolist(),raw_tiles=list(self.rays.counts))
        return result,notes
