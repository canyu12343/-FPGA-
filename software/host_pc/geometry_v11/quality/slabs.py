"""Measure the six supporting planes in the coordinates of one rigid pose.

Treat the orientation determined by the two-eye proposal as a separate
observation. A shift of the far boundary leaves the near boundary fixed.
No table of object sizes, optical scaling labels or reference image is read.
"""
import cv2
import numpy as np
from .. import measure
from ..panels import need
from ..joint import lines,bundle
from ..optics import projective as pg
from . import photo_bundle,silhouette

B=lines.COEFFICIENTS
SEL=np.c_[1.-B,B]


def level(orientation,up):
    """Shortest rotation from the estimated upright to the support normal."""
    axis=np.cross(orientation[0],up)
    size=np.linalg.norm(axis)
    need(orientation[0]@up>.97,"tilt_conflict")
    if size<1e-10:return orientation
    turn=cv2.Rodrigues(axis*(np.arcsin(size)/size))[0]
    return orientation@turn.T


def preparation(chart,eyes,q,valid,item,*,photometry=True):
    seed=pg.Pose.read(item["corners"],chart.cam)
    base=seed.points()
    data=bundle.quantized_observations(chart.cam,base,q,valid)
    groups=[]
    for routine in (lines.extract,silhouette.paired):
        try:groups.append(routine(eyes,base,chart.cam,4.))
        except measure.NUMERIC:continue
    need(groups,"missing_straight_edges")
    delta=np.zeros_like(data.code)
    report=dict(used=0)
    if photometry:
        try:
            selected,offset,report=photo_bundle.observe(data,seed,eyes)
            delta[selected]=offset
        except measure.NUMERIC:
            pass
    return System(chart,seed,data,groups,delta,report,item["method"])


class System:
    def __init__(self,chart,seed,data,groups,delta,report,method):
        self.chart,self.seed,self.data,self.groups=chart,seed,data,groups
        self.delta,self.report,self.method=delta,report,method
        self.axis=data.ray[:,3].astype(int)
        self.i0=self.axis+3*(data.index[self.axis]!=0)
        self.scale=seed.displacement()
        self.before=lines.projection(seed.points(),chart.cam)

    def jac(self,pose,divisor,photo):
        camera=self.chart.cam
        p=pose.points()
        axes=pose.axes
        g=SEL[:,None,:]*np.tile(axes.T,(1,2))[None]*self.scale
        uv,duv=pg.optical(camera,p,g)
        rows=[]
        for edges in self.groups:
            e,j=pg.strokes(edges,uv,duv)
            sigma=np.tile(edges.spread,2)*np.sqrt(len(self.groups))*divisor
            rows.append((e.ravel(),j.reshape(-1,6),1./sigma,.62))
        dist=np.sum(axes*p[self.data.index],axis=1)[self.axis]
        need(abs(dist).min()>1.,"grazing_plane")
        pred=np.sum(axes[self.axis]*self.data.ray[:,:3],axis=1)
        pred*=camera["fx"]*camera["baseline_mm"]/dist
        jac=np.zeros((len(pred),6))
        jac[np.arange(len(pred)),self.i0]=-self.scale*pred/dist
        rows.append((pred-self.data.code-photo*self.delta,jac,self.data.inverse_sigma,.18))
        foot=p[::2].mean(0)
        n=self.chart.n
        rows.append((np.array([n@foot+self.chart.h]),(n@g[::2].mean(0))[None],
                     np.array([1./np.hypot(2.,.004*foot[2])]),8.))
        residual,jac,weight,noise=zip(*rows)
        m=np.hstack(weight)
        r=np.hstack(residual)
        smooth=np.concatenate([np.full(len(x),s) for x,s in zip(residual,noise,strict=True)])
        return r,np.vstack(jac),m,smooth

    def solve(self,*,gravity=False,photo=0.,divisor=1.,subset=None):
        seed=self.seed
        axes=level(seed.axes,self.chart.n) if gravity else seed.axes
        need(np.allclose(axes@axes.T,np.eye(3),atol=1e-5),"orthogonality")
        # Regularise a boundary in projected pixels. Weakly observable recesses
        # can have larger metric uncertainty but cannot ignore stereo scale.
        width=np.sqrt(np.maximum(.025,1.-axes[:,2]**2))
        prior=np.tile(2./width,2)
        keep=np.arange(6) if subset is None else np.asarray(subset)
        x=np.zeros(6)
        def shape():
            a,b=x[:3]*self.scale,x[3:]*self.scale
            return pg.Pose(seed.center+(.5*(a+b))@axes,axes,seed.side+b-a,seed.cam)
        for k in range(6):
            pose=shape()
            r,j,w,s=self.jac(pose,divisor,photo)
            jtw=j.T*(w*w/np.hypot(1.,r/s))
            step=jtw@j+np.diag(1./prior**2)
            rhs=-jtw@r-x/prior**2
            direction=np.linalg.solve(step[np.ix_(keep,keep)],rhs[keep])
            x[keep]+=direction
            if np.max(abs(direction))<.001:break
        pose=shape()
        need(min(pose.side)>0,"empty")
        v=pose.points()
        shift=np.linalg.norm(lines.projection(v,seed.cam)-self.before,axis=2).max()
        signed=self.data.error(v,seed.cam)
        m=measure.geometry(pose.side[[1,2,0]],v,seed.cam)
        return dict(m,method=self.method,shift=float(shift),signed_change=x.tolist(),
                    native_px=float(np.median(abs(signed))),tiles=self.data.counts,
                    spread=np.sqrt(np.diag(np.linalg.inv(step))).tolist(),photometry=self.report)
