"""Finite silhouettes must end in both eyes. No hidden padding at an image edge."""
import numpy as np
from geometry_v11.joint import lines
from geometry_v11.panels import need

# Combined radius for Census, median, ZNCC and an extra sample of the remap.
# Conservative admission bound for this experiment only.
CLEAR=3+2+5+1


def check(pos,observations):
    z=np.asarray(observations)
    need(z.shape==(3,) and np.isfinite(z).all() and np.min(z)>0.,"invalid_fold")
    pair=np.stack((pos["left"],pos["right"]))
    need(pair.shape==(2,8,2) and np.isfinite(pair).all(),"invalid_corners")
    free=np.minimum(pair,[639.,479.]-pair).min(axis=(1,2))
    need(free.min()>=CLEAR,"stereo_exterior_missing")
    # On the two walls of a convex prism, the visible hinge is the nearest
    # of the three vertical bearings. Allow up to half a pixel in two-image
    # location differences; occluded edges are never silently re-assigned.
    crowd=max(z[0],z[2])-z[1]
    need(crowd<=.5,"reversed_hinge")
    return dict(room_px=free.tolist(),fold_gap=float(-crowd))


def follow(eyes,pos,cam):
    """Observe how each contact and rim continues beyond the lateral edges.

    The outside samples are measured in image coordinates. Do not extend
    the connecting line into the predicted rear face along a 3-D ray.
    """
    s=np.array(pos["corners"])
    need(lines.facing(s,cam)[0,1:].all(),"different_topology")
    end=7 if lines.facing(s,cam)[1,0] else 1
    pair=lines.projection(s,cam)
    # Trace towards the end of the vertical silhouette, independently
    # for the contour coming from the hinge and the receding lid ridge.
    ids=np.array([[0,2],[end,3],[0,4],[end,5]])
    u=pair[:,ids[:,1]]
    tangent=u-pair[:,ids[:,0]]
    size=np.linalg.norm(tangent,axis=2,keepdims=True)
    need(size.min()>6.,"unresolved_contact")
    along=tangent/size
    normal=along[:,:,[1,0]]*[1.,-1.]
    steps=np.arange(3.,11.)
    offsets=np.r_[-1.*steps,steps]
    base=u[:,:,None]+offsets[:,None]*along[:,:,None]
    shifts=np.arange(-3.,3.1,.5)
    xy=base[:,:,:,None]+normal[:,:,None,None]*shifts[:,None]
    raw=np.stack([lines.sample(image,p) for image,p in zip(eyes,xy,strict=True)])
    diff=raw[...,5:]-raw[...,:-5]
    both=np.minimum(abs(diff[0]),abs(diff[1]))*(diff[0]*diff[1]>0.)
    response=np.minimum(1.,both.max(2)/20.)
    inner,outer=np.split(response,2,axis=1)
    eligible=steps[None,:]<.78*size.min(axis=0)
    inside=np.sum(inner*eligible,axis=1)/np.maximum(1,eligible.sum(1))
    outside=outer.mean(axis=1)
    return dict(inner=inside.tolist(),outer=outside.tolist(),gain=(inside-outside).tolist())
