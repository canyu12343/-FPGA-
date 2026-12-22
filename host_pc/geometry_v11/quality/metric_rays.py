"""Recover effective ray shifts from the exact hardware remap addresses.

This analysis never edits a frame, a camera model or a Q6 code. Estimate a
single range transfer for an existing supported rigid pose. The left projection
must remain unchanged. No assumed physical extents, distance tiers or labels.
"""
from dataclasses import dataclass
import numpy as np
import cv2
from ..panels import need
from ..joint import lines
from .ray_scale import robust


def raw_pixels(maps):
    """The addresses and four-bit fractions entering the two bilinear reads."""
    y,x=np.mgrid[:480,:640]
    nominal=np.stack((x,y),axis=2).astype(float)
    raw=[]
    for valid,(ix,iy,wx,wy) in maps:
        need(valid.shape==(480,640) and valid.any(),"missing_grid")
        pixels=np.stack((ix+wx/16.,iy+wy/16.),axis=2)
        need((pixels[valid]>=0.).all() and (pixels[valid]<[639,479]).all(),"invalid_address")
        raw.append((np.ascontiguousarray(pixels,dtype='d'),valid))
    need(len(raw)==2,"pair")
    return raw,nominal


def fields(pair,maps,cam,sigma):
    """Express each measured ray in a virtual rectified pair using the
    installed image scale and principal point. Only the baseline can differ.
    Smooth the displacement, not the disparities or the images. A matching
    window observes a neighbourhood, not an impulse at its centre.
    """
    need(cam["d_cx"]==0 and cam["fx"]==cam["fy"] and sigma>=0,"rectified_camera")
    raw,base=raw_pixels(maps)
    r1,r2,_,p2,*_=cv2.stereoRectify(pair.K[0],pair.D[0],pair.K[1],pair.D[1],
                                        (640,480),pair.R,pair.T)
    baseline=float(np.linalg.norm(pair.T))
    need(np.isclose(p2[0,3]/p2[0,0],-baseline),"horizontal_baseline")
    out=[]
    for (sensor,valid),k,d,r in zip(raw,pair.K,pair.D,(r1,r2),strict=True):
        original=sensor[valid].reshape(-1,1,2)
        points=cv2.undistortPointsIter(original,k,d,r,None,(3,20,1.e-11)).reshape(-1,2)
        disp=np.zeros_like(base)
        disp[valid]=points*cam["fx"]+[cam["cx"],cam["cy"]]-base[valid]
        need(np.isfinite(disp).all(),"singular_optics")
        if sigma:
            def blur(a):
                return cv2.GaussianBlur(a,(0,0),sigma,borderType=cv2.BORDER_REFLECT)
            disp=blur(disp)/np.maximum(1.e-8,blur(valid.astype(float)))[...,None]
        out.append(np.where(valid[...,None],disp,np.nan))
    return Rays(np.array(out),baseline,cam)


def interpolate(values,xy):
    """Subpixel lookup with no 1/32 px sampler rounding."""
    x,y=np.asarray(xy,float).T
    need(np.isfinite(x+y).all() and np.all((x>=0)&(x<639)&(y>=0)&(y<479)),
         "out_of_calibration")
    i,j=x.astype(int),y.astype(int)
    s,t=(x-i)[:,None],(y-j)[:,None]
    p=(1.-s)*values[j,i]+s*values[j,i+1]
    q=(1.-s)*values[j+1,i]+s*values[j+1,i+1]
    result=(1.-t)*p+t*q
    need(np.isfinite(result).all(),"invalid_map_sample")
    return result


@dataclass
class Rays:
    offsets: np.ndarray
    baseline: float
    cam: dict

    def transfer(self,uv,q):
        left=interpolate(self.offsets[0],uv)
        right=interpolate(self.offsets[1],uv-np.column_stack((q,np.zeros_like(q))))
        delta=left-right
        need(np.all(q+delta[:,0]>1.) and np.max(abs(delta))<1.,"outside_optical_model")
        return ((q+delta[:,0])*self.cam["baseline_mm"]/self.baseline,delta)

    def summarize(self):
        d=self.offsets[0]-self.offsets[1]
        use=np.all(np.isfinite(d),axis=-1)
        return dict(valid=int(use.sum()),baseline=self.baseline,
                    delta_percentiles=np.percentile(d[use],[5,50,95],axis=0).tolist())

    def correction(self,gauge,data,*,refit=False):
        """Apply the optical perturbation at the actual matched samples.
        For transfer only, evaluate the correction on the fitted plane.
        For a new fit, compare the corrected codes directly with that plane.
        """
        p=gauge.pose
        need(p.cam==self.cam,"camera_mismatch")
        xy=data.ray[:,:2]*self.cam["fx"]+[self.cam["cx"],self.cam["cy"]]
        pred=data.code+data.error(p.points(),self.cam)
        reference=data.code if refit else pred
        corrected,residual=self.transfer(xy,reference)
        hint=robust(pred,corrected,data.inverse_sigma)
        hint.update(refit=refit,median_shift=np.median(residual,axis=0).tolist(),
                    p95_abs_shift=np.percentile(abs(residual),95,axis=0).tolist())
        result=gauge.apply(hint)
        revised=lines.projection(np.asarray(result["corners"]),self.cam)
        drift=float(np.linalg.norm(revised-lines.projection(p.points(),self.cam),axis=-1).max())
        need(drift<=.4,"second_eye_conflict")
        result["optical_transfer"]=dict(shift=drift,live_calibration_changed=False)
        return result
