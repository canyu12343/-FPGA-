"""Experimental stereo-scale witnesses. All horizontal rays are fixed in the left view.

Recover only the global metric scale of an existing pose. Changes to shape, focal
length, original disparity samples and camera IDs are out of scope. Depth cues
share pixels; their spread is descriptive and is not a confidence interval.
"""
from dataclasses import dataclass
import numpy as np
from .. import measure,support_profile
from ..panels import need
from ..joint import bundle,lines
from ..optics import projective as pg
from . import photo_bundle


def repeated_axes(frames):
    """Emulate the E98/E99 bit on earlier pixels. No confidence bit is modified."""
    tally=np.zeros((480,640),dtype=np.uint8)
    for f in frames:
        tally+=support_profile.reference(f["disp_q"],f["conf"])
    return tally>len(frames)//2


def robust(predicted,observed,precision):
    """Estimate inverse range multiplier under pixel residuals.

    Each ray's derivative is its predicted disparity. Treat correlations
    upstream by limiting effective tile count and total precision per face.
    """
    a=np.asarray(predicted,float)
    b=np.asarray(observed,float)
    w=np.asarray(precision,float)
    valid=(a>0.)&(b>0.)&(w>0.)&np.isfinite(a+b+w)
    need(np.count_nonzero(valid)>=6,"too_few_rays")
    a,b,w=a[valid],b[valid],w[valid]
    ratio=b/a
    order=np.argsort(ratio)
    s=np.cumsum((a*w)[order]**2)
    k=ratio[order[np.searchsorted(s,.5*s[-1])]]
    r=b-a*k
    # The effective per-ray spread includes texture and model residuals, not
    # just the six fractional bits. A single outlier cannot set this scale.
    band=max(1./64.,1.4826*float(np.median(abs(r-np.median(r)))))
    for _ in range(8):
        t=w*w/np.hypot(1.,(b-a*k)/band)
        update=(t*b)@a/((t*a)@a)
        if abs(update-k)<1.e-8:break
        k=update
    need(.9<k<1.1 and np.isfinite(k),"incompatible_scale")
    return dict(factor=float(1./k),rays=len(a),band=float(band),
                before_px=float(np.median(abs(b-a))),after_px=float(np.median(abs(b-a*k))))


@dataclass(frozen=True)
class Gauge:
    pose: pg.Pose
    method: str

    @classmethod
    def read(cls,model,cam):
        return cls(pg.Pose.read(model["corners"],cam),model["method"])

    def apply(self,hint):
        factor=hint["factor"]
        p=self.pose
        need(np.isfinite(factor) and .9<factor<1.1,"large_scale_change")
        updated=measure.geometry(p.side[[1,2,0]]*factor,p.points()*factor,p.cam)
        uv=lines.projection(p.points(),p.cam)[0]
        need(np.max(abs(uv-updated["left"]))<1.e-5,"left_image_changed")
        return dict(updated,method=self.method,scale_observation=hint)

    def ground(self,support):
        base=self.pose.points()[::2].mean(0)
        separation=-np.dot(base,support["normal"])
        need(separation>0.,"invalid_support")
        return dict(factor=float(support["height_mm"]/separation))

    def sample(self,med,stable):
        return bundle.quantized_observations(self.pose.cam,self.pose.points(),med,stable)

    def stereo(self,data):
        diag=data.code+data.error(self.pose.points(),self.pose.cam)
        return robust(diag,data.code,data.inverse_sigma)

    def optical(self,data,eyes):
        diag=data.code+data.error(self.pose.points(),self.pose.cam)
        take,offset,report=photo_bundle.observe(data,self.pose,eyes)
        hint=robust(diag[take],data.code[take]+offset,data.inverse_sigma[take])
        return dict(hint,patches=report)
