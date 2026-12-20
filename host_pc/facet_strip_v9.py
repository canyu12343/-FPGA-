"""Facet-specific strip statistics for the optical cuboid trial.

For each exterior segment the adjacent visible facet is determined separately
in each camera. Interior patches estimate that facet's contrast and spatial
covariance.  If that panel is unresolved, use the whole interior estimate.
"""
import cv2
import numpy as np
from visible_faces_v9 import panels
import outline_statistics_v9 as optics


def condition(img,uv,polys,mode="both"):
    p=optics.prepare(img,uv)
    h,w=img.shape
    x,y=np.maximum(0,np.floor(uv.min(axis=0)-28).astype(int))
    ex,ey=np.minimum([w,h],np.ceil(uv.max(axis=0)+29).astype(int))
    im=img[y:ey,x:ex]
    def depth(indices):
        mask=np.zeros(im.shape,np.uint8)
        cv2.fillConvexPoly(mask,np.rint((uv[indices]-[x,y])*16).astype("i"),1,shift=4)
        return cv2.distanceTransform(mask,cv2.DIST_L2,5)
    hull=p["hull"]
    inside=depth(hull)
    foreground=inside>min(4.,.45*inside.max())
    fg,_=optics._texture(im,foreground,0)
    floor=fg-p["gap"]
    strips=optics._strips(uv,hull,img.shape)
    count=len(p["idx"])
    ratios=np.ones(count)
    edges={}
    for pi,poly in enumerate(polys):
        d=depth(poly)
        if d.max()<2.65:continue
        mask=(d>min(3.75,.56*d.max()))&(inside>2.5)
        if mask.sum()<36:continue
        f=[optics._texture(im,mask,ax) for ax in (0,1)]
        ratio=(f[0][0]-floor)/p["gap"]
        if not .25<ratio<3.:continue
        for i,j in zip(poly,np.roll(poly,-1)):
            edges[frozenset((i,j))]=(ratio,f,pi)
    offset=0
    matched=0
    for pts,major,edge in strips:
        key=frozenset((hull[edge],hull[(edge+1)%len(hull)]))
        if key in edges:
            ratio,f,pi=edges[key]
            if mode!="cov":ratios[offset:offset+len(pts)]=ratio
            if mode!="mean":p["foreground"][offset:offset+len(pts)]=f[major][1]
            matched+=len(pts)
        offset+=len(pts)
    if offset!=count:raise ValueError("strip_assembly")
    # Transform each strip into a common contrast scale. This changes
    # log |C| by a constant independent of shape, leaving its gradient intact.
    p["offset"]/=ratios[:,None]
    scale=ratios[:,None,None]**2
    for tag in ("background","foreground","noise"):p[tag]=p[tag]/scale
    p["facet_fraction"]=matched/count
    return p


def fit(images,q,n,b,basis,cam,locked_std=None,soft=None,keep_height=False,*,mode="both"):
    usage=[]
    def model(img,uv,e):
        _,polys=panels(q,n,b,basis,cam,e)
        params=condition(img,uv,polys,mode)
        usage.append(params["facet_fraction"])
        return params
    answer,info=optics.refine(images,q,n,b,basis,cam,locked_std,soft,keep_height,patch_model=model)
    for eye in (0,1):
        a=panels(q,n,b,basis,cam,eye)[1]
        b0=panels(answer,n,b,basis,cam,eye)[1]
        if not np.array_equal(a,b0):raise ValueError("panel_transition")
    return answer,dict(info,facet_usage=usage)
